//! One child process the window runs: its output lines arrive through a channel, its input lines leave through
//! another, and it is stopped as a whole process group. Nothing here blocks the caller.

use std::ffi::OsString;
use std::io::{BufRead, BufReader, Read, Write};
use std::os::unix::process::CommandExt;
use std::path::PathBuf;
use std::process::{Child, Command, Stdio};
use std::sync::Arc;
use std::sync::mpsc::{self, Receiver, Sender, TryRecvError};
use std::thread;
use std::time::{Duration, Instant};

pub const STOP_GRACE: Duration = Duration::from_secs(2);
const EXIT_DRAIN: Duration = Duration::from_millis(500);
const SCAN_EVERY: Duration = Duration::from_secs(1);

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Task {
    pub pid: u32,
    pub parent: u32,
    pub group: u32,
    pub start: u64,
    pub name: String,
}

pub fn parse_stat(text: &str) -> Option<Task> {
    let (head, rest) = text.rsplit_once(')')?;
    let (pid, name) = head.split_once(" (")?;
    let fields: Vec<&str> = rest.split_whitespace().collect();
    Some(Task {
        pid: pid.trim().parse().ok()?,
        parent: fields.get(1)?.parse().ok()?,
        group: fields.get(2)?.parse().ok()?,
        start: fields.get(19)?.parse().ok()?,
        name: name.to_string(),
    })
}

fn tasks() -> Vec<Task> {
    let Ok(entries) = std::fs::read_dir("/proc") else {
        return Vec::new();
    };
    entries
        .filter_map(Result::ok)
        .filter(|entry| {
            entry
                .file_name()
                .to_string_lossy()
                .bytes()
                .all(|b| b.is_ascii_digit())
        })
        .filter_map(|entry| std::fs::read_to_string(entry.path().join("stat")).ok())
        .filter_map(|text| parse_stat(&text))
        .collect()
}

pub fn descendants(all: &[Task], root: u32) -> Vec<Task> {
    let mut found: Vec<Task> = Vec::new();
    let mut parents = vec![root];
    while let Some(parent) = parents.pop() {
        for task in all.iter().filter(|task| task.parent == parent) {
            if !found.iter().any(|known| known.pid == task.pid) {
                parents.push(task.pid);
                found.push(task.clone());
            }
        }
    }
    found
}

pub type Wake = Arc<dyn Fn() + Send + Sync>;

const TOOLCHAIN_VARS: [&str; 6] = [
    "RUSTUP_TOOLCHAIN",
    "RUSTC",
    "RUSTC_WRAPPER",
    "RUSTC_WORKSPACE_WRAPPER",
    "RUSTDOC",
    "RUSTFLAGS",
];

pub fn inherited(name: &str) -> bool {
    !(TOOLCHAIN_VARS.contains(&name) || name == "CARGO" || name.starts_with("CARGO_"))
}

pub fn child_env(
    parent: impl IntoIterator<Item = (OsString, OsString)>,
    spec: &[(String, String)],
) -> Vec<(OsString, OsString)> {
    let mut env: Vec<(OsString, OsString)> = parent
        .into_iter()
        .filter(|(name, _)| name.to_str().is_some_and(inherited))
        .collect();
    env.extend(
        spec.iter()
            .map(|(name, value)| (OsString::from(name), OsString::from(value))),
    );
    env
}

#[derive(Debug, Clone, PartialEq)]
pub struct Spec {
    pub program: String,
    pub args: Vec<String>,
    pub cwd: PathBuf,
    pub env: Vec<(String, String)>,
}

#[derive(Debug, Default, PartialEq)]
pub struct Polled {
    pub lines: Vec<String>,
    pub exited: Option<Option<i32>>,
}

pub struct Proc {
    child: Child,
    lines: Receiver<String>,
    stdin: Sender<String>,
    stopping: Option<Instant>,
    grace: Duration,
    exited_at: Option<(Instant, Option<i32>)>,
    reported: bool,
    known: Vec<Task>,
    next_scan: Option<Instant>,
}

impl Proc {
    pub fn spawn(spec: &Spec, wake: &Wake) -> Result<Proc, String> {
        let mut command = Command::new(&spec.program);
        command
            .args(&spec.args)
            .current_dir(&spec.cwd)
            .env_clear()
            .envs(child_env(std::env::vars_os(), &spec.env))
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .process_group(0);
        let mut child = command
            .spawn()
            .map_err(|e| format!("cannot run {} in {}: {e}", spec.program, spec.cwd.display()))?;
        match start_threads(&mut child, wake) {
            Ok((lines, stdin)) => Ok(Proc {
                child,
                lines,
                stdin,
                stopping: None,
                grace: STOP_GRACE,
                exited_at: None,
                reported: false,
                known: Vec::new(),
                next_scan: None,
            }),
            Err(e) => {
                signal_group(child.id(), libc::SIGKILL);
                let _ = child.wait();
                Err(format!("cannot read the output of {}: {e}", spec.program))
            }
        }
    }

    pub fn with_grace(mut self, grace: Duration) -> Proc {
        self.grace = grace;
        self
    }

    pub fn running(&self) -> bool {
        !self.reported
    }

    pub fn send_line(&self, line: &str) {
        let _ = self.stdin.send(line.to_string());
    }

    pub fn stop(&mut self, quit_line: Option<&str>) {
        if self.stopping.is_some() || self.reported {
            return;
        }
        self.stopping = Some(Instant::now());
        match quit_line {
            Some(line) => self.send_line(line),
            None => {
                signal_group(self.child.id(), libc::SIGTERM);
                self.signal_known(libc::SIGTERM);
            }
        }
    }

    pub fn signal_named(&mut self, name: &str, signal: i32) -> usize {
        if self.reported {
            return 0;
        }
        self.scan();
        let mut sent = 0;
        for task in self.known.iter().filter(|task| task.name == name) {
            if still(task) {
                signal_pid(task.pid, signal);
                sent += 1;
            }
        }
        sent
    }

    fn scan(&mut self) {
        let all = tasks();
        for task in descendants(&all, self.child.id()) {
            if !self
                .known
                .iter()
                .any(|known| known.pid == task.pid && known.start == task.start)
            {
                self.known.push(task);
            }
        }
    }

    fn signal_known(&mut self, signal: i32) {
        if self.exited_at.is_none() {
            self.scan();
        }
        for task in &self.known {
            if still(task) {
                signal_pid(task.pid, signal);
                if task.group == task.pid {
                    signal_group(task.pid, signal);
                }
            }
        }
    }

    pub fn poll(&mut self) -> Polled {
        let mut polled = Polled::default();
        if self.reported {
            return polled;
        }
        let mut disconnected = false;
        loop {
            match self.lines.try_recv() {
                Ok(line) => polled.lines.push(line),
                Err(TryRecvError::Empty) => break,
                Err(TryRecvError::Disconnected) => {
                    disconnected = true;
                    break;
                }
            }
        }
        if self.exited_at.is_none() && self.next_scan.is_none_or(|at| Instant::now() >= at) {
            self.scan();
            self.next_scan = Some(Instant::now() + SCAN_EVERY);
        }
        if self.exited_at.is_none() {
            if let Ok(Some(status)) = self.child.try_wait() {
                self.exited_at = Some((Instant::now(), status.code()));
            } else if self.stopping.is_some_and(|at| at.elapsed() >= self.grace) {
                signal_group(self.child.id(), libc::SIGKILL);
                self.signal_known(libc::SIGKILL);
            }
        }
        if let Some((at, code)) = self.exited_at
            && (disconnected || at.elapsed() >= EXIT_DRAIN)
        {
            signal_group(self.child.id(), libc::SIGKILL);
            self.signal_known(libc::SIGKILL);
            self.reported = true;
            polled.exited = Some(code);
        }
        polled
    }
}

impl Drop for Proc {
    fn drop(&mut self) {
        if self.reported {
            return;
        }
        self.signal_known(libc::SIGKILL);
        signal_group(self.child.id(), libc::SIGKILL);
        let _ = self.child.wait();
    }
}

fn still(task: &Task) -> bool {
    std::fs::read_to_string(format!("/proc/{}/stat", task.pid))
        .ok()
        .and_then(|text| parse_stat(&text))
        .is_some_and(|now| now.start == task.start)
}

fn signal_pid(pid: u32, signal: i32) {
    if let Ok(pid) = i32::try_from(pid)
        && pid > 1
    {
        // SAFETY: MARV-S-001
        unsafe {
            libc::kill(pid, signal);
        }
    }
}

fn signal_group(pid: u32, signal: i32) {
    if let Ok(pid) = i32::try_from(pid)
        && pid > 1
    {
        // SAFETY: MARV-S-002
        unsafe {
            libc::kill(-pid, signal);
        }
    }
}

fn start_threads(
    child: &mut Child,
    wake: &Wake,
) -> std::io::Result<(Receiver<String>, Sender<String>)> {
    let missing = || std::io::Error::other("no pipe");
    let stdout = child.stdout.take().ok_or_else(missing)?;
    let stderr = child.stderr.take().ok_or_else(missing)?;
    let mut stdin = child.stdin.take().ok_or_else(missing)?;
    let (line_tx, line_rx) = mpsc::channel::<String>();
    for stream in [Box::new(stdout) as Box<dyn Read + Send>, Box::new(stderr)] {
        let tx = line_tx.clone();
        let wake = Arc::clone(wake);
        thread::Builder::new()
            .name("gcs-dev-reader".to_string())
            .spawn(move || read_lines(stream, &tx, &wake))?;
    }
    let (in_tx, in_rx) = mpsc::channel::<String>();
    thread::Builder::new()
        .name("gcs-dev-writer".to_string())
        .spawn(move || {
            for line in in_rx {
                if writeln!(stdin, "{line}")
                    .and_then(|()| stdin.flush())
                    .is_err()
                {
                    break;
                }
            }
        })?;
    Ok((line_rx, in_tx))
}

fn read_lines(stream: Box<dyn Read + Send>, tx: &Sender<String>, wake: &Wake) {
    let mut reader = BufReader::new(stream);
    let mut bytes = Vec::new();
    loop {
        bytes.clear();
        match reader.read_until(b'\n', &mut bytes) {
            Ok(0) | Err(_) => return,
            Ok(_) => {
                let text = String::from_utf8_lossy(&bytes);
                let line = text.trim_end_matches(['\n', '\r']).to_string();
                if tx.send(line).is_err() {
                    return;
                }
                wake();
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn wake() -> Wake {
        Arc::new(|| {})
    }

    fn sh(script: &str) -> Spec {
        Spec {
            program: "sh".to_string(),
            args: vec!["-c".to_string(), script.to_string()],
            cwd: std::env::temp_dir(),
            env: vec![("DEV_TEST".to_string(), "yes".to_string())],
        }
    }

    fn run_to_end(proc: &mut Proc) -> (Vec<String>, Option<i32>) {
        let mut lines = Vec::new();
        let deadline = Instant::now() + Duration::from_secs(10);
        while Instant::now() < deadline {
            let polled = proc.poll();
            lines.extend(polled.lines);
            if let Some(code) = polled.exited {
                return (lines, code);
            }
            thread::sleep(Duration::from_millis(5));
        }
        panic!("the child did not end in 10 s");
    }

    #[test]
    fn the_lines_of_both_streams_arrive_and_the_exit_code_is_reported() {
        let Ok(mut proc) = Proc::spawn(
            &sh("echo out $DEV_TEST; echo err >&2; printf 'cr\\r\\n'; exit 7"),
            &wake(),
        ) else {
            panic!("sh starts");
        };
        let (mut lines, code) = run_to_end(&mut proc);
        lines.sort();
        assert_eq!(lines, vec!["cr", "err", "out yes"]);
        assert_eq!(code, Some(7));
        assert!(!proc.running());
        assert_eq!(proc.poll(), Polled::default());
    }

    #[test]
    fn the_toolchain_of_the_parent_does_not_reach_the_child() {
        let parent = [
            ("PATH", "/usr/bin"),
            ("HOME", "/home/u"),
            ("RUSTUP_TOOLCHAIN", "1.100.1"),
            ("RUSTC", "rustc"),
            ("RUSTC_WRAPPER", "sccache"),
            ("RUSTDOC", "rustdoc"),
            ("RUSTFLAGS", "-Cx"),
            ("CARGO", "/bin/cargo"),
            ("CARGO_TARGET_DIR", "/t"),
            ("CARGO_MANIFEST_DIR", "/m"),
            ("CARGOX", "kept"),
        ]
        .map(|(k, v)| (OsString::from(k), OsString::from(v)));
        let env = child_env(parent, &[("FEATURES".to_string(), "hil".to_string())]);
        let names: Vec<&str> = env.iter().filter_map(|(k, _)| k.to_str()).collect();
        assert_eq!(names, ["PATH", "HOME", "CARGOX", "FEATURES"]);

        assert!(std::env::vars().any(|(k, _)| k.starts_with("CARGO")));
        let Ok(mut proc) = Proc::spawn(&sh("env"), &wake()) else {
            panic!("sh starts");
        };
        let (lines, code) = run_to_end(&mut proc);
        assert_eq!(code, Some(0));
        assert!(lines.iter().any(|l| l == "DEV_TEST=yes"), "{lines:?}");
        let leaked: Vec<&String> = lines
            .iter()
            .filter(|l| l.split('=').next().is_some_and(|name| !inherited(name)))
            .collect();
        assert!(leaked.is_empty(), "{leaked:?}");
        assert!(lines.iter().any(|l| l.starts_with("PATH=")), "{lines:?}");
    }

    #[test]
    fn a_line_sent_reaches_the_input_of_the_child() {
        let Ok(mut proc) = Proc::spawn(&sh("read a; read b; echo got:$a:$b"), &wake()) else {
            panic!("sh starts");
        };
        proc.send_line("arm");
        proc.send_line("thr 0.5");
        let (lines, code) = run_to_end(&mut proc);
        assert_eq!(lines, vec!["got:arm:thr 0.5"]);
        assert_eq!(code, Some(0));
    }

    #[test]
    fn a_quit_line_ends_a_child_that_listens_for_it() {
        let Ok(mut proc) = Proc::spawn(&sh("read l; echo bye $l"), &wake()) else {
            panic!("sh starts");
        };
        proc.stop(Some("quit"));
        let (lines, code) = run_to_end(&mut proc);
        assert_eq!(lines, vec!["bye quit"]);
        assert_eq!(code, Some(0));
    }

    #[test]
    fn a_child_that_ignores_quit_is_killed_after_the_grace() {
        let Ok(proc) = Proc::spawn(&sh("sleep 30"), &wake()) else {
            panic!("sh starts");
        };
        let mut proc = proc.with_grace(Duration::from_millis(300));
        let started = Instant::now();
        proc.stop(Some("quit"));
        let (_, code) = run_to_end(&mut proc);
        assert_eq!(code, None);
        assert!(started.elapsed() >= Duration::from_millis(300));
        assert!(started.elapsed() < Duration::from_secs(5));
    }

    #[test]
    fn stopping_without_a_quit_line_ends_the_whole_group_and_then_kills_a_stubborn_one() {
        let Ok(proc) = Proc::spawn(&sh("sleep 30 & wait"), &wake()) else {
            panic!("sh starts");
        };
        let mut proc = proc.with_grace(Duration::from_millis(300));
        proc.stop(None);
        let (_, code) = run_to_end(&mut proc);
        assert_eq!(code, None);

        let Ok(proc) = Proc::spawn(&sh("trap '' TERM; sleep 30 & wait"), &wake()) else {
            panic!("sh starts");
        };
        let mut proc = proc.with_grace(Duration::from_millis(300));
        proc.stop(None);
        let (_, code) = run_to_end(&mut proc);
        assert_eq!(code, None);
    }

    #[test]
    fn dropping_the_handle_kills_the_child_and_what_it_started() {
        let Ok(proc) = Proc::spawn(&sh("sleep 31 & echo $!; wait"), &wake()) else {
            panic!("sh starts");
        };
        let mut proc = proc;
        let deadline = Instant::now() + Duration::from_secs(10);
        let mut pid = None;
        while pid.is_none() && Instant::now() < deadline {
            pid = proc
                .poll()
                .lines
                .first()
                .and_then(|l| l.parse::<i32>().ok());
            thread::sleep(Duration::from_millis(5));
        }
        let Some(pid) = pid else {
            panic!("the background pid was printed");
        };
        drop(proc);
        let deadline = Instant::now() + Duration::from_secs(5);
        let gone = loop {
            // SAFETY: MARV-S-003
            let alive = unsafe { libc::kill(pid, 0) } == 0
                && std::fs::read_to_string(format!("/proc/{pid}/stat"))
                    .is_ok_and(|s| !s.contains(") Z "));
            if !alive || Instant::now() > deadline {
                break !alive;
            }
            thread::sleep(Duration::from_millis(20));
        };
        assert!(gone, "process {pid} survived the drop");
    }

    #[test]
    fn the_stat_line_gives_the_parent_group_start_and_name() {
        let line = "4242 (gz sim (gui)) S 2806 4242 1526699 0 -1 4194560 1 0 0 0 0 0 0 0 20 0 9 0 777123 1 2";
        assert_eq!(
            parse_stat(line),
            Some(Task {
                pid: 4242,
                parent: 2806,
                group: 4242,
                start: 777_123,
                name: "gz sim (gui)".to_string(),
            })
        );
        assert_eq!(parse_stat("garbage"), None);
        let all = [
            Task {
                pid: 10,
                parent: 1,
                group: 10,
                start: 0,
                name: "sh".to_string(),
            },
            Task {
                pid: 11,
                parent: 10,
                group: 10,
                start: 0,
                name: "ruby".to_string(),
            },
            Task {
                pid: 12,
                parent: 11,
                group: 12,
                start: 0,
                name: "server".to_string(),
            },
            Task {
                pid: 13,
                parent: 1,
                group: 13,
                start: 0,
                name: "other".to_string(),
            },
        ];
        let pids: Vec<u32> = descendants(&all, 10).iter().map(|t| t.pid).collect();
        assert_eq!(pids, [11, 12]);
    }

    #[test]
    fn a_grandchild_in_a_group_of_its_own_is_ended_with_the_child() {
        let Ok(mut proc) = Proc::spawn(&sh("setsid sh -c 'sleep 33' & echo $!; sleep 30"), &wake())
        else {
            panic!("sh starts");
        };
        let deadline = Instant::now() + Duration::from_secs(10);
        let mut pid = None;
        while pid.is_none() && Instant::now() < deadline {
            pid = proc
                .poll()
                .lines
                .first()
                .and_then(|l| l.parse::<i32>().ok());
            thread::sleep(Duration::from_millis(5));
        }
        let Some(pid) = pid else {
            panic!("the grandchild pid was printed");
        };
        thread::sleep(Duration::from_millis(1200));
        proc.poll();
        let mut proc = proc.with_grace(Duration::from_millis(300));
        proc.stop(None);
        let _ = run_to_end(&mut proc);
        let deadline = Instant::now() + Duration::from_secs(5);
        let gone = loop {
            let alive = std::fs::read_to_string(format!("/proc/{pid}/stat"))
                .is_ok_and(|s| !s.contains(") Z "));
            if !alive || Instant::now() > deadline {
                break !alive;
            }
            thread::sleep(Duration::from_millis(20));
        };
        assert!(gone, "process {pid} in its own group survived the stop");
    }

    #[test]
    fn a_program_that_does_not_exist_is_an_error_not_a_panic() {
        let spec = Spec {
            program: "/nonexistent/marv-hil".to_string(),
            args: Vec::new(),
            cwd: std::env::temp_dir(),
            env: Vec::new(),
        };
        let Err(message) = Proc::spawn(&spec, &wake()) else {
            panic!("a missing program does not start");
        };
        assert!(
            message.contains("cannot run /nonexistent/marv-hil"),
            "{message}"
        );
    }
}
