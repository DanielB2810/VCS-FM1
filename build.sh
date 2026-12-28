#!/bin/sh
set -eu

cd "$(dirname "$0")"

export JIELI_TOOLCHAIN="${JIELI_TOOLCHAIN:-$HOME/.jieli/toolchain}"
export AC79_SDK="${AC79_SDK:-$HOME/fw-AC79_AIoT_SDK}"

PY="${PYTHON:-python3}"

# Prepare the application directory.
mkdir -p app
cp app.c app.h fm1.toml app/

# Copy the screen-reader words file.
if [ -f words.tsv ]; then
    cp words.tsv app/
elif [ -f template/words.tsv ]; then
    cp template/words.tsv app/
else
    echo "ERROR: words.tsv not found"
    exit 1
fi

# Copy documentation if available.
if [ -d docs ]; then
    cp -R docs app/
fi

# Obtain the platform files if they are missing.
if [ ! -d bsp ]; then
    git clone --recursive \
        https://github.com/charlesvestal/fm1-base.git \
        /tmp/vcs3-fm1-base

    cd /tmp/vcs3-fm1-base
    git checkout f5e3afd
    git submodule update --init --recursive

    cd "$OLDPWD"
    cp -R /tmp/vcs3-fm1-base/bsp ./bsp

    # Supply missing font assets.
    if [ -d /tmp/vcs3-fm1-base/assets/fonts ]; then
        mkdir -p assets/fonts
        cp -n /tmp/vcs3-fm1-base/assets/fonts/* assets/fonts/
 
