#!/usr/bin/env bash
set -u
cd "$(dirname "$0")/.." || exit 1

usage() {
    cat <<'USAGE'
Usage: tools/check.sh [fast] [--negative]
Every gate of this workspace, stopping at the first failing step:
  0. toolchain    tools/toolchain.sh: rustc is the compiler rust-toolchain.toml pins (not under RUSTUP_TOOLCHAIN); nothing
                  else runs otherwise
  1. docs         CLAUDE.md and README.md are the only tracked Markdown; CLAUDE.md is the one line @README.md; README.md
                  has at most 60 lines and links only to tracked files
  2. comments     tools/comments.py: no comment token in a crate that declares [package.metadata.marv] comment-free; every
                  `// SAFETY: MARV-S-<n>` in a tracked .rs file is a table of tools/safety.toml and every table is used;
                  then tools/units.py: the unit rule of tools/units.toml in a crate that declares unit-names; then the
                  crates that declare neither yet are listed (a ratchet, not a failure)
  3. clippy       every workspace member's manifest has [lints] workspace = true; then
                  cargo clippy --workspace --all-targets --locked -- -D warnings
  4. fmt          cargo fmt --all --check
  5. deps         tools/deps.py: each crate's [package.metadata.marv] forbidden-deps, against cargo tree on the host target
  6. test         cargo test --workspace --locked
  7. review       tools/review.py with the watched files and package rule of tools/review.toml, a review list against main, not a
                  gate: which watched files changed, and which tests of main have a changed body or are gone; it fails
                  only on a tool error
  8. drift        when the sibling checkout MARV-V2-firmware (next to this repository's root) exists, each of
                  tools/toolchain.sh, comments.py, units.py, units.toml and review.py equals its copy in
                  MARV-V2-firmware/tools byte for byte; with no such directory the step prints `check: step 8 SKIPPED`
fast: steps 0 to 5 and 8 (no test, no review list), not with --negative, and its last line says so.
--negative, full run only, also requires each negative control to fail its tool for its reason:
  toolchain       RUSTUP_TOOLCHAIN=stable tools/check.sh fast exits 1 with a FAILED line naming the pinned compiler and
                  reaches no step after 0
  docs            the docs check on temporary git trees: a third tracked Markdown file, a CLAUDE.md that is not
                  @README.md, a README.md of 61 lines and a README.md linking to an untracked file each fail naming it;
                  the tree of README.md and CLAUDE.md alone passes
  comments        tools/comments.py --file on a temporary file of a line, a block, an outer and an inner doc comment, the doc
                  attributes #[doc = ..], #![doc = ..] and #[cfg_attr(.., doc = ..)], and two strings holding `//`: exits 1 with
                  a FAIL line for each of the seven and none for the strings; a file holding only `// SAFETY: MARV-S-001` exits 0;
                  a file with a syntax error exits 2; a file holding `// SAFETY: MARV-S-999999` exits 1 with a FAIL line naming it;
                  --register a copy of tools/safety.toml with one extra unused table exits 1 with a FAIL line naming it
  units           tools/units.py --file on the firmware's temporary file of nineteen float items that break the rule and
                  fourteen that keep it: exits 1 with a FAIL line for each of the nineteen; a syntax error exits 2;
                  --vocabulary a file with an empty meaning exits 2
  review          tools/review.py --files on two temporary files: a changed, a removed, a names-only and a renamed test give
                  one REVIEW line each, a reformatted, a moved, a comment-only and an added test none
  lint-contracts  cargo clippy on a temporary crate with this workspace's [workspace.lints] table and one #[allow] without a
                  reason exits 101 naming allow_attributes_without_reason; the same crate with a reason passes
  deps            tools/deps.py on a temporary copy of the workspace in which marv-cli depends on eframe exits 1 with a FAIL
                  line marv-cli -> eframe and no FAIL line for another package
  drift           the drift comparison on a copy of tools/ with one byte appended to comments.py fails naming it (only
                  when step 8 ran)
Exit 0 only if every step gave the required result.
USAGE
}

fail() {
    echo "check: FAILED at step: $1" >&2
    exit 1
}

negative=0
selector=""
readme_max_lines=60
firmware_dir="$(cd .. && pwd)/MARV-V2-firmware"
drift_tools="toolchain.sh comments.py units.py units.toml review.py"
for arg in "$@"; do
    case "$arg" in
        fast) [ -z "$selector" ] || { usage >&2; exit 2; }; selector="$arg" ;;
        --negative) negative=1 ;;
        -h|--help) usage; exit 0 ;;
        *) usage >&2; exit 2 ;;
    esac
done
if [ "$selector" = fast ] && [ "$negative" -eq 1 ]; then
    usage >&2
    exit 2
fi

docs_check() {
    local root="$1" tracked_markdown readme_lines target
    tracked_markdown="$(git -C "$root" ls-files '*.md' | tr '\n' ' ')"
    [ "$tracked_markdown" = "CLAUDE.md README.md " ] || { echo "docs: the tracked Markdown is not CLAUDE.md and README.md alone: $tracked_markdown"; return 1; }
    [ "$(cat "$root/CLAUDE.md")" = "@README.md" ] || { echo "docs: CLAUDE.md is not the one line @README.md"; return 1; }
    readme_lines="$(wc -l < "$root/README.md")"
    [ "$readme_lines" -le "$readme_max_lines" ] || { echo "docs: README.md has $readme_lines lines, at most $readme_max_lines"; return 1; }
    for target in $(grep -oE '(\]\(|(src|href)=")[^)"#]+' "$root/README.md" | sed -E 's/^(\]\(|(src|href)=")//' | grep -vE '^https?://'); do
        [ -n "$(git -C "$root" ls-files "$target")" ] || { echo "docs: README.md links to $target, which is not tracked"; return 1; }
    done
}

drift_check() {
    local dir="$1" tool status=0
    for tool in $drift_tools; do
        cmp -s "$dir/$tool" "$firmware_dir/tools/$tool" || { echo "drift: tools/$tool differs from $firmware_dir/tools/$tool"; status=1; }
    done
    return "$status"
}

lint_crate() {
    mkdir -p "$1/src"
    cp rust-toolchain.toml "$1/"
    { printf '[package]\nname = "lint-negative"\nversion = "0.0.0"\nedition = "2024"\npublish = false\n\n[lints]\nworkspace = true\n\n[workspace]\n\n'
      awk '/^\[/ {s = ($0 ~ /^\[workspace\.lints\./)} s' Cargo.toml; } >"$1/Cargo.toml"
    printf '%s\nfn unused() {}\n\nfn main() {}\n' "$2" >"$1/src/main.rs"
}

work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT

echo "== step 0: toolchain"
tools/toolchain.sh || fail "rustc is not the pinned compiler (tools/toolchain.sh)"
echo "== step 1: docs"
docs_check . || fail "docs"
echo "== step 2: comments"
python3 tools/comments.py || fail "comments"
python3 tools/units.py || fail "comments: units"
cargo metadata --format-version 1 --no-deps --offline --locked | python3 -c '
import json, sys
for p in sorted(json.load(sys.stdin)["packages"], key=lambda p: p["name"]):
    marv = (p.get("metadata") or {}).get("marv") or {}
    missing = [k for k in ("comment-free", "unit-names") if marv.get(k) is not True]
    if missing:
        print("comments: not yet opted in: %s (%s)" % (p["name"], ", ".join(missing)))
' || fail "comments: opt-in list"
echo "== step 3: clippy"
cargo metadata --format-version 1 --no-deps --offline --locked | python3 -c '
import json, sys, tomllib
bad = [p["name"] for p in json.load(sys.stdin)["packages"] if (tomllib.load(open(p["manifest_path"], "rb")).get("lints") or {}).get("workspace") is not True]
for name in bad:
    print(f"clippy: {name} does not declare [lints] workspace = true")
sys.exit(1 if bad else 0)
' || fail "clippy: workspace lints"
cargo clippy --workspace --all-targets --locked -- -D warnings || fail "clippy"
echo "== step 4: fmt"
cargo fmt --all --check || fail "fmt"
echo "== step 5: deps"
python3 tools/deps.py || fail "deps"
if [ "$selector" != fast ]; then
    echo "== step 6: test"
    cargo test --workspace --locked || fail "test"
    echo "== step 7: review list (against main, not a gate)"
    python3 tools/review.py || fail "review"
fi
echo "== step 8: drift"
drift_ran=0
if [ -d "$firmware_dir/tools" ]; then
    drift_ran=1
    drift_check tools || fail "drift: a copied tool differs from MARV-V2-firmware's"
    echo "drift: $drift_tools equal $firmware_dir/tools byte for byte"
else
    echo "check: step 8 SKIPPED: no MARV-V2-firmware checkout next to this one, the copied tools were not compared"
fi
if [ "$selector" = fast ]; then
    echo "check: fast steps passed (0 to 5 and 8): no test was run and no review list was made"
    exit 0
fi

if [ "$negative" -eq 1 ]; then
    echo "== negative control: toolchain"
    RUSTUP_TOOLCHAIN=stable tools/check.sh fast >"$work/check-toolchain.log" 2>&1
    status=$?
    cat "$work/check-toolchain.log"
    named="$(grep -c '^check: FAILED at step: rustc is not the pinned compiler' "$work/check-toolchain.log")"
    reached="$(grep -c '^== step [1-9]' "$work/check-toolchain.log")"
    echo "negative toolchain: RUSTUP_TOOLCHAIN=stable tools/check.sh fast exit $status (1 required), FAILED lines naming the pinned compiler $named (1 required), steps reached after 0 $reached (0 required)"
    { [ "$status" -eq 1 ] && [ "$named" -eq 1 ] && [ "$reached" -eq 0 ]; } || fail "negative control toolchain"
    echo "== negative control: docs"
    docs_tree() {
        rm -rf "$work/docs" && mkdir "$work/docs" && git -C "$work/docs" init -q || return 1
        printf '@README.md\n' >"$work/docs/CLAUDE.md"
        printf '# R\n' >"$work/docs/README.md"
    }
    docs_case() {
        git -C "$work/docs" add -A
        docs_check "$work/docs" >"$work/check-docs-$1.log" 2>&1
        local status=$? named
        named="$(grep -c "$2" "$work/check-docs-$1.log")"
        cat "$work/check-docs-$1.log"
        echo "negative docs $1: exit $status (${3} required), lines /$2/ $named (${4} required)"
        [ "$status" -eq "$3" ] && [ "$named" -eq "$4" ]
    }
    docs_tree || fail "negative docs: no temporary git tree"
    docs_case clean '^docs: ' 0 0 || fail "negative control docs: the clean tree"
    printf '# E\n' >"$work/docs/extra.md"
    docs_case extra '^docs: the tracked Markdown is not CLAUDE.md and README.md alone: CLAUDE.md README.md extra.md $' 1 1 || fail "negative control docs: a third Markdown file"
    docs_tree && printf 'see README.md\n' >"$work/docs/CLAUDE.md"
    docs_case claude '^docs: CLAUDE.md is not the one line @README.md$' 1 1 || fail "negative control docs: CLAUDE.md"
    docs_tree && seq 1 $((readme_max_lines + 1)) >"$work/docs/README.md"
    docs_case long "^docs: README.md has $((readme_max_lines + 1)) lines, at most $readme_max_lines\$" 1 1 || fail "negative control docs: README.md length"
    docs_tree && printf '[x](notes/untracked.txt)\n' >"$work/docs/README.md" && mkdir "$work/docs/notes" && printf 'x\n' >"$work/docs/notes/untracked.txt"
    git -C "$work/docs" add README.md CLAUDE.md
    docs_check "$work/docs" >"$work/check-docs-link.log" 2>&1
    status=$?
    cat "$work/check-docs-link.log"
    named="$(grep -c '^docs: README.md links to notes/untracked.txt, which is not tracked$' "$work/check-docs-link.log")"
    echo "negative docs link: exit $status (1 required), lines naming notes/untracked.txt $named (1 required)"
    { [ "$status" -eq 1 ] && [ "$named" -eq 1 ]; } || fail "negative control docs: a link to an untracked file"
    echo "== negative control: comments"
    printf '#![doc = "inner attribute"]\n// line\n/* block */\n/// outer\nfn f() {\n    //! inner\n}\nconst A: &str = "// in a string";\nconst B: &str = r#"/* in a raw string */"#;\n#[doc = "attribute"]\nstruct D;\n#[cfg_attr(all(), doc = "conditional")]\nstruct E;\n' >"$work/comments-negative.rs"
    python3 tools/comments.py --file "$work/comments-negative.rs" >"$work/check-comments.log" 2>&1
    status=$?
    grep '^FAIL comments: ' "$work/check-comments.log"
    failing="$(grep -c '^FAIL comments: ' "$work/check-comments.log")"
    strings="$(grep -c '^FAIL comments: .*in a \(raw \)\?string' "$work/check-comments.log")"
    printf '// SAFETY: MARV-S-001\n' >"$work/comments-safety.rs"
    python3 tools/comments.py --file "$work/comments-safety.rs" >"$work/check-comments-safety.log" 2>&1
    safety=$?
    printf '// SAFETY: MARV-S-999999\n' >"$work/comments-unknown.rs"
    python3 tools/comments.py --file "$work/comments-unknown.rs" >"$work/check-comments-unknown.log" 2>&1
    unknown=$?
    grep '^FAIL comments: ' "$work/check-comments-unknown.log"
    unknown_named="$(grep -c '^FAIL comments: .*MARV-S-999999' "$work/check-comments-unknown.log")"
    { cat tools/safety.toml; printf '\n[MARV-S-999998]\nclaim = "unused"\n'; } >"$work/safety-unused.toml"
    python3 tools/comments.py --register "$work/safety-unused.toml" >"$work/check-comments-unused.log" 2>&1
    unused=$?
    grep '^FAIL comments: ' "$work/check-comments-unused.log"
    unused_named="$(grep -c '^FAIL comments: MARV-S-999998 ' "$work/check-comments-unused.log")"
    printf 'fn f() {\n    let x = ;\n' >"$work/comments-broken.rs"
    python3 tools/comments.py --file "$work/comments-broken.rs" >"$work/check-comments-broken.log" 2>&1
    broken=$?
    cat "$work/check-comments-broken.log"
    echo "negative comments: comments.py --file exit $status (1 required), FAIL lines $failing (7 required), naming a string $strings (0 required); only a safety identifier: exit $safety (0 required); a syntax error: exit $broken (2 required); an unknown id: exit $unknown (1 required), FAIL lines naming it $unknown_named (1 required); an unused id: exit $unused (1 required), FAIL lines naming it $unused_named (1 required)"
    { [ "$status" -eq 1 ] && [ "$failing" -eq 7 ] && [ "$strings" -eq 0 ] && [ "$safety" -eq 0 ] && [ "$broken" -eq 2 ] && [ "$unknown" -eq 1 ] && [ "$unknown_named" -eq 1 ] && [ "$unused" -eq 1 ] && [ "$unused_named" -eq 1 ]; } || fail "negative control comments"
    echo "== negative control: units"
    printf 'pub struct S {\n    pub speed: f32,\n    v_ms: f32,\n    pub alt_m: f32,\n    pub timeout_ms: u32,\n}\npub fn climb() -> f32 {\n    0.0\n}\nfn wait(delay_ms: f32) {}\npub fn hold(level: f32) {}\npub fn range_m() -> (f32, f32) {\n    (0.0, 0.0)\n}\nfn gain() -> f32 {\n    1.0\n}\npub fn x_mps() -> f32 {\n    0.0\n}\npub fn arm_after(timeout_ms: u64) {}\npub type Grid = [[f32; 3]; 3];\npub type Pair = (f32, f32);\npub type Slot = u32;\npub fn tuple((a, b_m): (f32, f32)) {}\npub fn tuple_ok((a_m, b_m): (f32, f32)) {}\npub fn skip(_: f32) {}\npub fn skip_ok(_speed_mps: f32) {}\npub fn matrix(p: &mut Grid) {}\npub fn slot(s: Slot) {}\npub fn span_m() -> Pair {\n    (0.0, 0.0)\n}\npub fn scale<T: Into<f32>>(v: T) {}\npub fn count<T: Into<u32>>(v: T) {}\nmacro_rules! make {\n    () => {\n        1.0f32\n    };\n}\nmacro_rules! plain {\n    () => {\n        1u8\n    };\n}\nmake_all!(f32);\npub struct Meters(pub f32);\npub struct Id(pub u8);\npub enum Reading {\n    Raw(f32),\n}\npub trait Limit {\n    const MAX: f32;\n    const SLOTS: u32;\n}\npub trait Source {\n    type Out;\n    fn read(&self) -> Self::Out;\n}\nimpl Source for Meters {\n    type Out = f32;\n    fn read(&self) -> Self::Out {\n        self.0\n    }\n}\nuse core::primitive::f32 as Real;\nuse core::primitive::u32 as Count;\npub trait Sup: Into<f32> {}\npub trait Whole: Into<u32> {}\npub fn bound<T: Sup>(v: T) {}\npub fn bound_ok<T: Whole>(v: T) {}\npub fn renamed(x: Real) {}\npub fn renamed_ok(x: Count) {}\n' >"$work/units-negative.rs"
    python3 tools/units.py --file "$work/units-negative.rs" >"$work/check-units.log" 2>&1
    status=$?
    grep '^FAIL units: ' "$work/check-units.log"
    failing="$(grep -c '^FAIL units: ' "$work/check-units.log")"
    named=0
    for want in 'speed: f32' 'v_ms: f32' 'climb: () -> f32' 'wait::delay_ms: f32' 'hold::level: f32' 'range_m: () -> (f32, f32)' \
        'tuple::a: (f32, f32)' 'skip::_: f32' 'matrix::p: &mut Grid' 'span_m: () -> Pair' 'scale::v: T' 'make: macro_rules!' \
        'make_all: macro invocation' 'Meters.0: f32' 'Raw.0: f32' 'MAX: f32' 'read: (&self) -> Self::Out' 'bound::v: T' 'renamed::x: Real'; do
        [ "$(grep -cF "FAIL units: $want | " "$work/check-units.log")" -eq 1 ] && named=$((named + 1))
    done
    printf 'pub struct S {\n    pub speed: f32\n' >"$work/units-broken.rs"
    python3 tools/units.py --file "$work/units-broken.rs" >"$work/check-units-broken.log" 2>&1
    broken=$?
    printf '[suffix]\nm = ""\n' >"$work/units-empty.toml"
    python3 tools/units.py --file "$work/units-negative.rs" --vocabulary "$work/units-empty.toml" >"$work/check-units-vocabulary.log" 2>&1
    vocabulary=$?
    echo "negative units: units.py --file exit $status (1 required), FAIL lines $failing (19 required), the nineteen named once each $named (19 required); a syntax error: exit $broken (2 required); an empty meaning: exit $vocabulary (2 required)"
    { [ "$status" -eq 1 ] && [ "$failing" -eq 19 ] && [ "$named" -eq 19 ] && [ "$broken" -eq 2 ] && [ "$vocabulary" -eq 2 ]; } || fail "negative control units"
    echo "== negative control: review"
    printf '#[test]\nfn edited() {\n    assert_eq!(1, 1);\n}\n#[test]\nfn removed() {\n    assert!(true);\n}\n#[test]\nfn reformatted() {\n    let a = 1; assert_eq!(a, 1);\n}\n#[test]\nfn moved() {\n    assert_eq!(2, 2);\n}\n#[test]\nfn other_name() {\n    assert_eq!(LIMIT, 3);\n}\n#[test]\nfn old_name() {\n    assert_eq!(4, 4);\n}\n#[test]\nfn commented() {\n    // a comment\n    assert_eq!(5, 5);\n}\n' >"$work/review-old.rs"
    printf '#[test]\nfn edited() {\n    assert_eq!(1, 2);\n}\n#[test]\nfn reformatted() {\n    let a   =\n        1;\n    assert_eq!(\n        a,\n        1\n    );\n}\nmod inner {\n    #[test]\n    fn moved() {\n        assert_eq!(2, 2);\n    }\n}\n#[test]\nfn added() {\n    assert_eq!(6, 6);\n}\n#[test]\nfn other_name() {\n    assert_eq!(LIMIT_M, 3);\n}\n#[test]\nfn new_name() {\n    assert_eq!(4, 4);\n}\n#[test]\nfn commented() {\n    assert_eq!(5, 5);\n}\n' >"$work/review-new.rs"
    python3 tools/review.py --files "$work/review-old.rs" "$work/review-new.rs" >"$work/check-review.log" 2>&1
    status=$?
    cat "$work/check-review.log"
    changed="$(grep -c '^REVIEW test changed: p edited | ' "$work/check-review.log")"
    gone="$(grep -c '^REVIEW test gone: p removed | ' "$work/check-review.log")"
    names="$(grep -c '^REVIEW test changed, names only: p other_name | ' "$work/check-review.log")"
    renamed="$(grep -c '^REVIEW test renamed: p old_name | ' "$work/check-review.log")"
    listed="$(grep -c '^REVIEW test ' "$work/check-review.log")"
    echo "negative review: review.py --files exit $status (0 required), changed line naming the edited test $changed, gone line naming the removed test $gone, names-only line naming the test with a renamed constant $names, renamed line naming the test with a new name $renamed (1 each required), REVIEW test lines $listed (4 required)"
    { [ "$status" -eq 0 ] && [ "$changed" -eq 1 ] && [ "$gone" -eq 1 ] && [ "$names" -eq 1 ] && [ "$renamed" -eq 1 ] && [ "$listed" -eq 4 ]; } || fail "negative control review"
    echo "== negative control: lint-contracts"
    lint_crate "$work/lint" '#[allow(dead_code)]'
    (cd "$work/lint" && cargo clippy --offline --target-dir "$work/lint-target" -- -D warnings) >"$work/check-lint-contracts.log" 2>&1
    status=$?
    grep -E '^error: `allow` attribute without' "$work/check-lint-contracts.log"
    named="$(grep -c "^error: \`allow\` attribute without specifying a reason" "$work/check-lint-contracts.log")"
    lint_crate "$work/lint" '#[allow(dead_code, reason = "the probe")]'
    (cd "$work/lint" && cargo clippy --offline --target-dir "$work/lint-target" -- -D warnings) >"$work/check-lint-contracts-reason.log" 2>&1
    reason=$?
    echo "negative lint-contracts: clippy on a crate with this workspace's lint table and an #[allow] without a reason exit $status (101 required), allow_attributes_without_reason errors $named (1 required); with a reason exit $reason (0 required)"
    { [ "$status" -eq 101 ] && [ "$named" -eq 1 ] && [ "$reason" -eq 0 ]; } || fail "negative control lint-contracts"
    echo "== negative control: deps"
    mkdir -p "$work/deps/tools"
    git ls-files -z crates Cargo.toml Cargo.lock | xargs -0 cp --parents -t "$work/deps" || fail "negative deps: copy the workspace"
    cp rust-toolchain.toml "$work/deps/"
    cp tools/deps.py "$work/deps/tools/"
    sed -i 's/^\[dependencies\]$/[dependencies]\neframe.workspace = true/' "$work/deps/crates/marv-cli/Cargo.toml"
    grep -q '^eframe.workspace = true$' "$work/deps/crates/marv-cli/Cargo.toml" || fail "negative deps: eframe not added to marv-cli in the copy"
    (cd "$work/deps" && cargo update --offline --workspace -q) || fail "negative deps: the copy's lock file"
    python3 "$work/deps/tools/deps.py" >"$work/check-deps.log" 2>&1
    status=$?
    grep '^FAIL deps: ' "$work/check-deps.log"
    named="$(grep -c '^FAIL deps: marv-cli -> eframe | crates/marv-cli/Cargo.toml | ' "$work/check-deps.log")"
    others="$(grep '^FAIL deps: ' "$work/check-deps.log" | grep -vc '^FAIL deps: marv-cli -> ')"
    echo "negative deps: deps.py on a copy where marv-cli depends on eframe exit $status (1 required), FAIL lines marv-cli -> eframe $named (1 required), FAIL lines for another package $others (0 required)"
    { [ "$status" -eq 1 ] && [ "$named" -eq 1 ] && [ "$others" -eq 0 ]; } || fail "negative control deps"
    if [ "$drift_ran" -eq 1 ]; then
        echo "== negative control: drift"
        mkdir "$work/drift"
        for tool in $drift_tools; do cp "tools/$tool" "$work/drift/"; done
        drift_check "$work/drift" >"$work/check-drift-clean.log" 2>&1
        clean=$?
        printf ' ' >>"$work/drift/comments.py"
        drift_check "$work/drift" >"$work/check-drift.log" 2>&1
        status=$?
        cat "$work/check-drift.log"
        named="$(grep -c '^drift: tools/comments.py differs from ' "$work/check-drift.log")"
        listed="$(grep -c '^drift: ' "$work/check-drift.log")"
        echo "negative drift: an unchanged copy exit $clean (0 required); with one byte appended to comments.py exit $status (1 required), lines naming it $named (1 required), drift lines $listed (1 required)"
        { [ "$clean" -eq 0 ] && [ "$status" -eq 1 ] && [ "$named" -eq 1 ] && [ "$listed" -eq 1 ]; } || fail "negative control drift"
    fi
fi
if [ "$drift_ran" -eq 0 ]; then
    echo "check: all steps passed, the drift comparison SKIPPED"
else
    echo "check: all steps passed"
fi
