#!/usr/bin/env bash
set -euo pipefail

if [[ $# -lt 2 ]]; then
  echo "usage: ubuntu_gnome_terminal.bash <title> <command> [args...]" >&2
  exit 2
fi

terminal_title="$1"
shift

export GDK_DISABLE="${GDK_DISABLE:-shm}"
export NO_AT_BRIDGE="${NO_AT_BRIDGE:-1}"

if [[ -d /usr/share/themes/Yaru-dark ]]; then
  export GTK_THEME="${GTK_THEME:-Yaru-dark}"
elif [[ -d /usr/share/themes/Yaru ]]; then
  export GTK_THEME="${GTK_THEME:-Yaru}"
fi

readonly profile_id="95894cfd-82f7-430d-af6e-84d168bc34f5"
readonly profile_name="Host Ubuntu Style"
readonly profile_path="/org/gnome/terminal/legacy/profiles:/:${profile_id}/"

dbus-run-session -- bash -c '
  set -euo pipefail

  profile_id="$1"
  profile_name="$2"
  profile_path="$3"
  terminal_title="$4"
  shift 4

  profile_schema="org.gnome.Terminal.Legacy.Profile:${profile_path}"

  # GNOME Terminal starts gnome-terminal-server through DBus activation. Push
  # these variables into the DBus activation environment so the server gets the
  # same Docker/X11 workarounds as this wrapper process.
  dbus-update-activation-environment GDK_DISABLE NO_AT_BRIDGE GTK_THEME

  # Mirror the host Ubuntu desktop defaults inside this temporary DBus session.
  # The terminal process runs in Docker, so it cannot directly consume the host
  # GNOME dconf database.
  gsettings set org.gnome.desktop.interface font-name "Ubuntu Sans 11"
  gsettings set org.gnome.desktop.interface document-font-name "Sans 11"
  gsettings set org.gnome.desktop.interface monospace-font-name "Ubuntu Sans Mono 13"
  gsettings set org.gnome.desktop.interface color-scheme "prefer-dark"
  if [[ -d /usr/share/themes/Yaru-dark ]]; then
    gsettings set org.gnome.desktop.interface gtk-theme "Yaru-dark"
  elif [[ -d /usr/share/themes/Yaru ]]; then
    gsettings set org.gnome.desktop.interface gtk-theme "Yaru"
  fi

  # Recreate the terminal profile inside this DBus session so Docker/root
  # defaults do not leak into the user-facing Pico terminals.
  gsettings set org.gnome.Terminal.ProfilesList list "['\''${profile_id}'\'']"
  gsettings set org.gnome.Terminal.ProfilesList default "${profile_id}"
  gsettings set "${profile_schema}" visible-name "${profile_name}"
  gsettings set "${profile_schema}" use-theme-colors true
  gsettings set "${profile_schema}" bold-color-same-as-fg true
  gsettings set "${profile_schema}" bold-is-bright false
  gsettings set "${profile_schema}" use-system-font true
  gsettings set "${profile_schema}" font "Ubuntu Sans Mono 13"
  gsettings set "${profile_schema}" scrollback-unlimited false
  gsettings set "${profile_schema}" audible-bell true

  exec gnome-terminal --wait --profile="${profile_name}" --title="${terminal_title}" -- "$@"
' bash "${profile_id}" "${profile_name}" "${profile_path}" "${terminal_title}" "$@"
