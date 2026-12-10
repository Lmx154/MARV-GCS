use std::collections::{HashMap, VecDeque};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{Receiver, Sender, channel};
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant};

use eframe::egui::{self, Rect, pos2};
use walkers::sources::{Attribution as SourceAttribution, TileSource as TileSourceTrait};
use walkers::{Style, Tile, TileId, TilePiece, Tiles};

use super::{ATTRIBUTION, OpenFreeMap};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Layer {
    Streets,
    Imagery,
}

pub const IMAGERY_CREDIT: &str = "Imagery: USGS The National Map";

pub struct UsgsImagery;

pub const IMAGERY_ZOOM: u8 = 16;

impl TileSourceTrait for UsgsImagery {
    fn tile_url(&self, tile_id: TileId) -> String {
        format!(
            "https://basemap.nationalmap.gov/arcgis/rest/services/USGSImageryOnly/MapServer/tile/{}/{}/{}",
            tile_id.zoom, tile_id.y, tile_id.x
        )
    }

    fn attribution(&self) -> SourceAttribution {
        SourceAttribution {
            text: IMAGERY_CREDIT,
            url: "https://www.usgs.gov/programs/national-geospatial-program/national-map",
            logo_light: None,
            logo_dark: None,
        }
    }

    fn max_zoom(&self) -> u8 {
        IMAGERY_ZOOM
    }
}

impl Layer {
    pub const ALL: [Layer; 2] = [Layer::Streets, Layer::Imagery];

    pub fn name(self) -> &'static str {
        match self {
            Layer::Streets => "Streets",
            Layer::Imagery => "Imagery",
        }
    }

    pub fn folder(self) -> &'static str {
        match self {
            Layer::Streets => "streets",
            Layer::Imagery => "imagery",
        }
    }

    pub fn url(self, tile: TileId) -> String {
        match self {
            Layer::Streets => OpenFreeMap.tile_url(tile),
            Layer::Imagery => UsgsImagery.tile_url(tile),
        }
    }

    pub fn tile_size(self) -> u32 {
        match self {
            Layer::Streets => OpenFreeMap.tile_size(),
            Layer::Imagery => UsgsImagery.tile_size(),
        }
    }

    pub fn max_zoom(self) -> u8 {
        match self {
            Layer::Streets => OpenFreeMap.max_zoom(),
            Layer::Imagery => UsgsImagery.max_zoom(),
        }
    }

    pub fn credit(self) -> &'static str {
        match self {
            Layer::Streets => ATTRIBUTION,
            Layer::Imagery => IMAGERY_CREDIT,
        }
    }

    pub fn tile_zoom(self, zoom_meas: f64) -> u8 {
        let offset = f64::from(self.tile_size() / 256).log2().round();
        (zoom_meas.round() - offset).clamp(0.0, f64::from(self.max_zoom())) as u8
    }

    pub fn tile_bytes(self) -> u64 {
        match self {
            Layer::Streets => 45_000,
            Layer::Imagery => 26_000,
        }
    }
}

pub type UrlOf = Arc<dyn Fn(Layer, TileId) -> String + Send + Sync>;

#[derive(Debug, PartialEq)]
pub enum Fetched {
    Bytes(Vec<u8>),
    Absent,
    Offline,
    Failed(String),
}

#[derive(Clone)]
pub struct Fetcher {
    root: Option<PathBuf>,
    pub offline: Arc<AtomicBool>,
    client: reqwest::blocking::Client,
    url: UrlOf,
}

static PART: AtomicU64 = AtomicU64::new(0);

impl Fetcher {
    pub fn new(root: Option<PathBuf>, offline: Arc<AtomicBool>, user_agent: &str) -> Option<Self> {
        let client = reqwest::blocking::Client::builder()
            .user_agent(user_agent)
            .connect_timeout(Duration::from_secs(8))
            .timeout(Duration::from_secs(30))
            .build()
            .ok()?;
        Some(Self::with(root, offline, client, Arc::new(Layer::url)))
    }

    pub fn with(
        root: Option<PathBuf>,
        offline: Arc<AtomicBool>,
        client: reqwest::blocking::Client,
        url: UrlOf,
    ) -> Self {
        Self {
            root,
            offline,
            client,
            url,
        }
    }

    pub fn is_offline(&self) -> bool {
        self.offline.load(Ordering::Relaxed)
    }

    fn path(&self, layer: Layer, tile: TileId) -> Option<PathBuf> {
        Some(
            self.root
                .as_ref()?
                .join(layer.folder())
                .join(tile.zoom.to_string())
                .join(tile.x.to_string())
                .join(tile.y.to_string()),
        )
    }

    pub fn is_stored(&self, layer: Layer, tile: TileId) -> bool {
        self.path(layer, tile).is_some_and(|path| path.is_file())
    }

    pub fn get(&self, layer: Layer, tile: TileId) -> Fetched {
        if let Some(path) = self.path(layer, tile)
            && let Ok(bytes) = std::fs::read(path)
        {
            return if bytes.is_empty() {
                Fetched::Absent
            } else {
                Fetched::Bytes(bytes)
            };
        }
        if self.is_offline() {
            return Fetched::Offline;
        }
        self.fetch(layer, tile)
    }

    pub fn fetch(&self, layer: Layer, tile: TileId) -> Fetched {
        let url = (self.url)(layer, tile);
        let response = match self.client.get(&url).send() {
            Ok(response) => response,
            Err(e) => return Fetched::Failed(e.without_url().to_string()),
        };
        let status = response.status();
        if status.as_u16() == 404 || status.as_u16() == 204 {
            self.keep(layer, tile, &[]);
            return Fetched::Absent;
        }
        if !status.is_success() {
            return Fetched::Failed(format!("HTTP {status}"));
        }
        match response.bytes() {
            Ok(bytes) if !bytes.is_empty() => {
                self.keep(layer, tile, &bytes);
                Fetched::Bytes(bytes.to_vec())
            }
            Ok(_) => Fetched::Failed("empty answer".to_string()),
            Err(e) => Fetched::Failed(e.without_url().to_string()),
        }
    }

    fn keep(&self, layer: Layer, tile: TileId, bytes: &[u8]) {
        let Some(path) = self.path(layer, tile) else {
            return;
        };
        let Some(folder) = path.parent() else {
            return;
        };
        let part = folder.join(format!(
            "{}.part{}",
            tile.y,
            PART.fetch_add(1, Ordering::Relaxed)
        ));
        let written = std::fs::create_dir_all(folder)
            .and_then(|()| std::fs::write(&part, bytes))
            .and_then(|()| std::fs::rename(&part, &path));
        if written.is_err() {
            let _ = std::fs::remove_file(&part);
        }
    }

    fn discard(&self, layer: Layer, tile: TileId) {
        if let Some(path) = self.path(layer, tile) {
            let _ = std::fs::remove_file(path);
        }
    }
}

struct Queue {
    items: Mutex<VecDeque<TileId>>,
    wake: Condvar,
    closed: AtomicBool,
}

const QUEUE_MAX: usize = 96;
const WORKERS: usize = 4;
const KEEP: usize = 600;
const RETRY_AFTER: Duration = Duration::from_secs(30);

enum Outcome {
    Loaded(Tile),
    Absent,
    Unavailable,
    Failed,
}

enum Entry {
    Pending,
    Ready(Tile),
    Missing(Retry),
}

enum Retry {
    Never,
    OnToggle,
    At(Instant),
}

pub struct DiskTiles {
    layer: Layer,
    fetcher: Fetcher,
    queue: Arc<Queue>,
    results: Receiver<(TileId, Outcome)>,
    slots: HashMap<TileId, (Entry, u64)>,
    clock: u64,
    was_offline: bool,
}

impl DiskTiles {
    pub fn new(layer: Layer, fetcher: Fetcher, style: Style, ctx: egui::Context) -> Self {
        let queue = Arc::new(Queue {
            items: Mutex::new(VecDeque::new()),
            wake: Condvar::new(),
            closed: AtomicBool::new(false),
        });
        let (sender, results) = channel();
        let style = Arc::new(style);
        for _ in 0..WORKERS {
            let (queue, fetcher, sender, style, ctx) = (
                queue.clone(),
                fetcher.clone(),
                sender.clone(),
                style.clone(),
                ctx.clone(),
            );
            std::thread::spawn(move || work(layer, &queue, &fetcher, &sender, &style, &ctx));
        }
        Self {
            layer,
            was_offline: fetcher.is_offline(),
            fetcher,
            queue,
            results,
            slots: HashMap::new(),
            clock: 0,
        }
    }

    fn take_results(&mut self) {
        while let Ok((tile, outcome)) = self.results.try_recv() {
            let entry = match outcome {
                Outcome::Loaded(tile) => Entry::Ready(tile),
                Outcome::Absent => Entry::Missing(Retry::Never),
                Outcome::Unavailable => Entry::Missing(Retry::OnToggle),
                Outcome::Failed => Entry::Missing(Retry::At(Instant::now() + RETRY_AFTER)),
            };
            self.slots.insert(tile, (entry, self.clock));
        }
    }

    fn request(&mut self, tile: TileId) {
        let dropped = {
            let Ok(mut items) = self.queue.items.lock() else {
                return;
            };
            items.push_front(tile);
            let dropped: Vec<TileId> = if items.len() > QUEUE_MAX {
                items.drain(QUEUE_MAX..).collect()
            } else {
                Vec::new()
            };
            self.queue.wake.notify_one();
            dropped
        };
        for old in dropped {
            self.slots.remove(&old);
        }
        self.slots.insert(tile, (Entry::Pending, self.clock));
    }

    fn evict(&mut self) {
        if self.slots.len() <= KEEP {
            return;
        }
        let mut stamps: Vec<u64> = self.slots.values().map(|(_, used)| *used).collect();
        stamps.sort_unstable();
        let oldest_kept = stamps[stamps.len() - KEEP * 2 / 3];
        self.slots.retain(|_, (_, used)| *used >= oldest_kept);
    }

    fn best_available(&mut self, tile: TileId) -> Option<TilePiece> {
        let mut zoom = tile.zoom;
        loop {
            let (from, uv) = piece_of(tile, zoom);
            if let Some((Entry::Ready(found), used)) = self.slots.get_mut(&from) {
                *used = self.clock;
                return Some(TilePiece::new(found.clone(), uv));
            }
            zoom = zoom.checked_sub(1)?;
        }
    }
}

impl Drop for DiskTiles {
    fn drop(&mut self) {
        self.queue.closed.store(true, Ordering::Relaxed);
        self.queue.wake.notify_all();
    }
}

fn piece_of(tile: TileId, zoom: u8) -> (TileId, Rect) {
    let steps = u32::from(tile.zoom - zoom);
    let scale = 2u32.pow(steps);
    let (x, y) = (tile.x / scale, tile.y / scale);
    let (dx, dy) = ((tile.x % scale) as f32, (tile.y % scale) as f32);
    let size = (scale as f32).recip();
    (
        TileId { x, y, zoom },
        Rect::from_min_max(
            pos2(dx * size, dy * size),
            pos2(dx * size + size, dy * size + size),
        ),
    )
}

impl Tiles for DiskTiles {
    fn at(&mut self, tile: TileId) -> Option<TilePiece> {
        self.clock += 1;
        self.take_results();
        let offline = self.fetcher.is_offline();
        if offline != self.was_offline {
            self.was_offline = offline;
            self.slots
                .retain(|_, (entry, _)| !matches!(entry, Entry::Missing(Retry::OnToggle)));
        }
        if tile.zoom > 30 || tile.x >= 1 << tile.zoom || tile.y >= 1 << tile.zoom {
            return None;
        }
        let wanted = piece_of(tile, tile.zoom.min(self.layer.max_zoom())).0;
        let ask = match self.slots.get_mut(&wanted) {
            None => true,
            Some((entry, used)) => {
                *used = self.clock;
                matches!(entry, Entry::Missing(Retry::At(at)) if Instant::now() >= *at)
            }
        };
        if ask {
            self.request(wanted);
            self.evict();
        }
        self.best_available(tile)
    }

    fn attribution(&self) -> SourceAttribution {
        match self.layer {
            Layer::Streets => OpenFreeMap.attribution(),
            Layer::Imagery => UsgsImagery.attribution(),
        }
    }

    fn tile_size(&self) -> u32 {
        self.layer.tile_size()
    }
}

fn work(
    layer: Layer,
    queue: &Queue,
    fetcher: &Fetcher,
    results: &Sender<(TileId, Outcome)>,
    style: &Style,
    ctx: &egui::Context,
) {
    loop {
        let tile = {
            let Ok(mut items) = queue.items.lock() else {
                return;
            };
            loop {
                if queue.closed.load(Ordering::Relaxed) {
                    return;
                }
                if let Some(tile) = items.pop_front() {
                    break tile;
                }
                items = match queue.wake.wait(items) {
                    Ok(items) => items,
                    Err(_) => return,
                };
            }
        };
        let outcome = match fetcher.get(layer, tile) {
            Fetched::Bytes(bytes) => {
                match Tile::new(&bytes, style, tile.zoom, layer.tile_size(), ctx) {
                    Ok(decoded) => Outcome::Loaded(decoded),
                    Err(_) => {
                        fetcher.discard(layer, tile);
                        Outcome::Failed
                    }
                }
            }
            Fetched::Absent => Outcome::Absent,
            Fetched::Offline => Outcome::Unavailable,
            Fetched::Failed(_) => Outcome::Failed,
        };
        if results.send((tile, outcome)).is_err() {
            return;
        }
        ctx.request_repaint();
    }
}

#[cfg(test)]
#[path = "tilestore_tests.rs"]
mod tests;
