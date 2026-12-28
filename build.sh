#!/bin/sh
set -eu

cd "$(dirname "$0")"

export JIELI_TOOLCHAIN="${JIELI_TOOLCHAIN:-$HOME/.jieli/toolchain}"
export AC79_SDK="${AC79_SDK:-$HOME/fw-AC79_AIoT_SDK}"

PY="${PYTHON:-python3}"

# Prepare application directory
mkdir -p app

cp app.c app/app.c
cp app.h app/app.h
cp fm1.toml app/fm1.toml

# Copy words.tsv
if [ -f words.tsv ]; then
    cp words.tsv app/words.tsv
elif [ -f template/words.tsv ]; then
    cp template/words.tsv app/words.tsv
else
    echo "ERROR: words.tsv not found"
    exit 1
fi

# Copy documentation
if [ -d docs ]; then
    cp -R docs app/
fi

# Download platform dependencies
if [ ! -d bsp ]; then

    BASE_DIR="$(mktemp -d)"
    trap 'rm -rf "$BASE_DIR"' EXIT HUP INT TERM

    git clone --recursive \
        https://github.com/charlesvestal/fm1-base.git \
        "$BASE_DIR/fm1-base"

    git -C "$BASE_DIR/fm1-base" checkout f5e3afd

    git -C "$BASE_DIR/fm1-base" \
        submodule update --init --recursive

    cp -R "$BASE_DIR/fm1-base/bsp" ./bsp

    # Copy required fonts
    if [ -d "$BASE_DIR/fm1-base/assets/fonts" ]; then
        mkdir -p assets/fonts

        cp -R "$BASE_DIR/fm1-base/assets/fonts/." \
            assets/fonts/
    fi

fi

# Verify required files
if [ ! -f bsp/loader/crt0_ldr.S ]; then
    echo "ERROR: crt0_ldr.S missing"
    exit 1
fi

if [ ! -f bsp/loader/loader.c ]; then
    echo "ERROR: loader.c missing"
    exit 1
fi

if [ ! -f app/fm1.toml ]; then
    echo "ERROR: fm1.toml missing"
    exit 1
fi

if [ ! -f app/words.tsv ]; then
    echo "ERROR: words.tsv missing"
    exit 1
fi

# Build firmware
exec "$PY" tools/build.py app "$@"
