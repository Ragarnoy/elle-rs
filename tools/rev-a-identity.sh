#!/usr/bin/env bash
# Says whether two commits build the same rev A firmware: the bytes that get
# flashed, for both airframes and the three build variants.
#
#   tools/rev-a-identity.sh BASE [HEAD]      # from the repository root
#
# Work on another board revision must leave these images alone, or explain the
# difference. A local tool, not a CI gate: a gain change differs, as it should.
#
# What would differ without a code change is taken out of both builds: the build
# timestamp, `git describe`, the source path, and the line numbers in panic
# messages. So an image from here is for comparing only. NEVER FLASH ONE.
set -euo pipefail

base=$(git rev-parse --verify "$1^{commit}")
head=$(git rev-parse --verify "${2:-HEAD}^{commit}")
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT

build() { # COMMIT OUTDIR
    rm -rf "$work/src"
    mkdir -p "$work/src" "$2"
    # --touch: `git archive` dates files by their commit, and cargo rebuilds by
    # date. Without it the second build reuses the first one's crates, and two
    # different commits can compare as identical.
    git archive "$1" | tar -x --touch -C "$work/src"
    local bin
    for bin in eagle dart; do
        local main="$work/src/crates/elle-$bin/src/main.rs"
        # Fail loudly if the timestamp moved: every image would then differ.
        [ "$(grep -c 'compile_time::unix!()' "$main")" = 1 ] ||
            { echo "no single compile_time::unix!() in elle-$bin/src/main.rs" >&2; exit 2; }
        sed -i 's/compile_time::unix!()/1_700_000_000_u64/' "$main"
        local variant features
        for variant in flight rpc rpcrc; do
            case $variant in
                flight) features="" ;;
                rpc) features="--no-default-features --features rpc-control,gnss" ;;
                rpcrc) features="--no-default-features --features rpc-control,rpc-rc,gnss" ;;
            esac
            # shellcheck disable=SC2086
            (cd "$work/src/crates/elle-$bin" &&
                RUSTC_BOOTSTRAP=1 RUSTFLAGS="-Zlocation-detail=none" \
                    CARGO_TARGET_DIR="$work/target" \
                    cargo build --locked --release $features) >"$work/log" 2>&1 ||
                { cat "$work/log" >&2; echo "elle-$bin $variant does not build at $1" >&2; exit 2; }
            cp "$work/target/thumbv8m.main-none-eabihf/release/$bin" "$2/$bin-$variant"
        done
    done
}

build "$base" "$work/base"
build "$head" "$work/head"

python3 -I - "$work/base" "$work/head" <<'PY'
import os, struct, sys

def load(path):
    """Address -> byte of every loadable segment (32-bit little-endian ELF)."""
    d = open(path, "rb").read()
    phoff, = struct.unpack_from("<I", d, 28)
    size, count = struct.unpack_from("<HH", d, 42)
    out = {}
    for i in range(count):
        kind, off, _, addr, filesz = struct.unpack_from("<5I", d, phoff + i * size)
        if kind == 1:
            out.update(zip(range(addr, addr + filesz), d[off:off + filesz]))
    return out

base, head = sys.argv[1:]
differ = 0
for name in sorted(os.listdir(base)):
    a, b = load(f"{base}/{name}"), load(f"{head}/{name}")
    assert len(a) > 100_000, f"{name}: no program found in the ELF"
    diff = sorted(k for k in a.keys() | b.keys() if a.get(k) != b.get(k))
    if not diff:
        print(f"{name:14} IDENTICAL  {len(a)} bytes")
        continue
    differ += 1
    words = sorted({k & ~3 for k in diff})
    print(f"{name:14} DIFFERENT  {len(a)} -> {len(b)} bytes, {len(words)} words differ")
    for w in words[:8]:
        old, new = (bytes(m.get(w + i, 0) for i in range(4)).hex() for m in (a, b))
        print(f"    {w:#010x}  {old} -> {new}")
sys.exit(1 if differ else 0)
PY
