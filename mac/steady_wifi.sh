#!/bin/bash
# steady_wifi.sh -- run mac_proxy.py with the Mac's Wi-Fi held steady.
#
# macOS keeps a second Wi-Fi link, AWDL (awdl0, plus llw0 on newer macOS), for
# AirDrop, Handoff, Sidecar, Universal Control and AirPlay. While it is up, the radio
# keeps leaving your network's channel to listen on Apple's, and packets wait:
# gaps of 50-200 ms, sometimes every second. The cockpit faults (UDP timeout) after
# 90 ms without a wheel packet.
#
# While the proxy runs, this script:
#   - holds awdl0 / llw0 down (macOS brings them back on demand, so it re-checks
#     every second), and brings them back up when the proxy exits, even if this
#     script is killed (the helper watches this script's process);
#   - keeps the Mac from idle-sleeping (caffeinate).
# AirDrop, Handoff, Sidecar, Universal Control and Apple Watch unlock stop working
# while it runs. Needs your password once (sudo, for ifconfig).
#
#   ./steady_wifi.sh --steer 0 --throttle 1 --brake 2            # instead of: python mac_proxy.py ...
#   ./steady_wifi.sh --steer 0 --throttle 1 --brake 2 --remote <pi-ip>   # if the Pi's IP needs setting
#   ./steady_wifi.sh --check [host]          # 30 s latency test, Wi-Fi left as it is
#   ./steady_wifi.sh --check-steady [host]   # the same with AWDL held down
#   (host defaults to the Wi-Fi router; better: the Pi's address)
# Runs the proxy with the same `python` your shell would (an active venv included);
# PYTHON=/path/to/python overrides.

set -u
DIR="$(cd "$(dirname "$0")" && pwd)"
IFACES="awdl0 llw0"
CHECK_SECONDS=30

if [ "$(id -u)" -eq 0 ]; then
	echo "Run this as yourself, not with sudo: it asks for the password when it needs it." >&2
	exit 1
fi

# Interfaces from $IFACES that exist and are up now (the ones to restore).
up_now() {
	local i
	for i in $IFACES; do
		ifconfig "$i" 2>/dev/null | head -1 | grep -q '<UP' && printf '%s ' "$i"
	done
}

# Root helper: holds the given interfaces down while process $1 lives, then brings
# them back up. Ignores Ctrl-C and hang-ups, so it always gets to restore them.
hold_down() {
	local owner=$1
	shift
	[ $# -eq 0 ] && return 0
	sudo -n /bin/sh -c '
		trap "" INT HUP
		trap "stop=1" TERM
		owner=$1; shift; stop=0
		alive() { # running, not finished (a zombie counts as finished)
			s=$(ps -p "$owner" -o stat= 2>/dev/null)
			[ -n "$s" ] && [ "${s#Z}" = "$s" ]
		}
		while [ $stop -eq 0 ] && alive; do
			for i in "$@"; do
				ifconfig "$i" 2>/dev/null | head -1 | grep -q "<UP" && ifconfig "$i" down
			done
			sleep 1
		done
		for i in "$@"; do ifconfig "$i" up; done
	' sh "$owner" "$@" &
	sleep 1.5 # let the first pass take them down
}

start_steady() {
	local held
	held=$(up_now)
	if [ -z "$held" ]; then
		echo "AWDL is already down."
	else
		echo "Holding down: $held(AirDrop, Handoff, Sidecar off until this stops)"
		sudo -v -p "Password for $(whoami), to hold AWDL down: " || exit 1
		# shellcheck disable=SC2086
		hold_down $$ $held
		if [ -n "$(up_now)" ]; then
			echo "Could not take down: $(up_now)" >&2
		fi
	fi
	caffeinate -i -w $$ &
}

check() {
	local host=${1:-$(route -n get default 2>/dev/null | awk '/gateway/{print $2}')}
	if [ -z "$host" ]; then
		echo "No host given and no default route." >&2
		exit 1
	fi
	echo "Pinging $host every 100 ms for $CHECK_SECONDS s (AWDL: $(up_now | grep -q . && echo up || echo down))..."
	ping -i 0.1 -c $((CHECK_SECONDS * 10)) "$host" 2>/dev/null | awk -F'time=' '
		/time=/ { split($2, a, " "); t = a[1]; n++; sum += t
		          if (t > max) max = t; if (t > 50) over50++; if (t > 90) over90++ }
		/packets transmitted/ { sent = $1 }
		END { lost = sent - n
		      printf "%d sent, %d lost | round trip: mean %.1f ms, max %.1f ms | over 50 ms: %d, over 90 ms: %d\n",
		             sent, lost, n ? sum / n : 0, max, over50, over90
		      if (over50 + lost == 0) print "Steady."
		      else print "Not steady: the cockpit faults after 90 ms without a packet." }'
}

case "${1:-}" in
--check)
	check "${2:-}"
	;;
--check-steady)
	start_steady
	check "${2:-}"
	;;
-h | --help)
	sed -n '2,24p' "$0"
	;;
*)
	# The same interpreter as `python mac_proxy.py` in this shell.
	PY=${PYTHON:-$(command -v python || command -v python3)}
	if [ -z "$PY" ]; then
		echo "No python found: activate your venv, or set PYTHON=/path/to/python." >&2
		exit 1
	fi
	"$PY" -c "import pygame" 2>/dev/null ||
		echo "Warning: $PY can't import pygame; set PYTHON= to the one you normally use." >&2
	echo "Proxy: $PY mac_proxy.py $*"
	start_steady
	echo
	# The proxy gets Ctrl-C and prints its summary; this script then exits and the
	# helper brings AWDL back up within a second. (A no-op handler, not '': an
	# ignored signal would stay ignored in the proxy too.)
	trap ':' INT
	"$PY" "$DIR/mac_proxy.py" "$@"
	status=$?
	echo "Wi-Fi back to normal (AWDL restored within a second)."
	exit $status
	;;
esac
