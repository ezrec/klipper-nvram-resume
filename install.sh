#!/bin/sh
# SPDX-License-Identifier: MIT
# Link nvram_resume.py into Klipper's extras and keep Klipper's checkout clean.
set -e
KLIPPER="${KLIPPER:-$HOME/klipper}"
here="$(cd "$(dirname "$0")" && pwd)"
ln -sfn "$here/nvram_resume.py" "$KLIPPER/klippy/extras/nvram_resume.py"
exclude="$KLIPPER/.git/info/exclude"
if [ -d "$KLIPPER/.git" ] && ! grep -qx 'klippy/extras/nvram_resume.py' "$exclude" 2>/dev/null; then
    echo 'klippy/extras/nvram_resume.py' >> "$exclude"
fi
echo "Linked $KLIPPER/klippy/extras/nvram_resume.py"
echo "Now: sudo systemctl restart klipper"
