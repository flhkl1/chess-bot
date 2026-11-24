#!/bin/sh
# feh slideshow of the springs / clock / scenery deck (ordered, captioned)
cd "$(dirname "$0")" && feh -F -D 8 --info 'cat captions/$(basename %F .png).txt' [0-9]*.png
