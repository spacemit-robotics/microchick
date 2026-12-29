#!/usr/bin/env bash
set -euo pipefail

if [[ $# -lt 1 ]]; then
  printf 'usage: %s COMMAND [ARG ...]\n' "$0" >&2
  exit 2
fi

user_id=$(id -u)
user_home=$(getent passwd "$user_id" | cut -d: -f6)

if [[ -z ${DISPLAY:-} ]]; then
  desktop_display=$(who | sed -n 's/.*(\(:[0-9][0-9]*\)).*/\1/p' | head -n 1)
  if [[ -n $desktop_display ]]; then
    export DISPLAY=$desktop_display
  elif [[ -S /tmp/.X11-unix/X0 ]]; then
    export DISPLAY=:0
  fi
fi

if [[ -z ${XAUTHORITY:-} ]]; then
  for authority_file in "$user_home/.Xauthority" "/run/user/$user_id/gdm/Xauthority"; do
    if [[ -r $authority_file ]]; then
      export XAUTHORITY=$authority_file
      break
    fi
  done
fi

if [[ -z ${XDG_RUNTIME_DIR:-} && -d /run/user/$user_id ]]; then
  export XDG_RUNTIME_DIR=/run/user/$user_id
fi
if [[ -z ${DBUS_SESSION_BUS_ADDRESS:-} && -S /run/user/$user_id/bus ]]; then
  export DBUS_SESSION_BUS_ADDRESS=unix:path=/run/user/$user_id/bus
fi

if [[ -z ${DISPLAY:-} ]]; then
  printf 'No local X11 display found. Log in to the desktop or set DISPLAY explicitly.\n' >&2
  exit 1
fi

if command -v xdpyinfo >/dev/null 2>&1; then
  if ! xdpyinfo -display "$DISPLAY" >/dev/null 2>&1; then
    printf 'Cannot access X11 display %s with XAUTHORITY=%s\n' "$DISPLAY" "${XAUTHORITY:-<unset>}" >&2
    exit 1
  fi
elif command -v xset >/dev/null 2>&1; then
  if ! xset -display "$DISPLAY" q >/dev/null 2>&1; then
    printf 'Cannot access X11 display %s with XAUTHORITY=%s\n' "$DISPLAY" "${XAUTHORITY:-<unset>}" >&2
    exit 1
  fi
fi

printf 'Using local display %s (XAUTHORITY=%s)\n' "$DISPLAY" "${XAUTHORITY:-<unset>}"
exec "$@"
