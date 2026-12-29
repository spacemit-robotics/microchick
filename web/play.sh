#!/bin/sh
# Play the chick sim in the browser: serves this directory on 127.0.0.1:8765 and opens the page.
exec sh "$(dirname "$0")/../scripts/run_web.sh" "$@"
