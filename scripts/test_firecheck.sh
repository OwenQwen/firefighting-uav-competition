#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
tmp=$(mktemp -d)
trap 'rm -f "$tmp/firecheck.sh" "$tmp/env.sh"; rmdir "$tmp"' EXIT
cp scripts/firecheck.sh "$tmp"
cat > "$tmp/env.sh" <<'SH'
timeout() {
    case "$5" in
        */vehicle_local_position)
            printf '%s: true\n' xy_valid z_valid v_xy_valid v_z_valid
            echo "dead_reckoning: false"
            echo "heading_good_for_control: $HEADING"
            ;;
        */vehicle_status_v1)
            if [[ $STATUS == missing ]]; then return 1; fi
            echo "pre_flight_checks_pass: true"
            echo "failsafe: $STATUS"
            ;;
        *) return 1 ;;
    esac
}
SH
HEADING=true STATUS=false bash "$tmp/firecheck.sh" | grep 'RESULT: READY'
for inputs in 'false false' 'true missing' 'true true'; do
    read -r h s <<< "$inputs"
    if HEADING=$h STATUS=$s bash "$tmp/firecheck.sh"; then exit 1; fi
done
