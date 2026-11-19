#!/bin/sh
cd "$(dirname "$0")" && feh -F -D 8 --info 'cat captions/$(basename %f .png | sed s/.jpg//).txt' [0-9]*
