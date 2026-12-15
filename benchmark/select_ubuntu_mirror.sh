#!/usr/bin/env bash
# Only replace an explicitly observed slow Ubuntu EC2 archive mirror.
# APT still authenticates signed Release metadata and package hashes.
# No ROS repository changes; no trust/key changes. Probe the same index
# byte range at each official Ubuntu endpoint before changing the URI.
set -euo pipefail
file=/etc/apt/sources.list.d/ubuntu.sources
original=http://us-west-2.ec2.archive.ubuntu.com/ubuntu
if [[ ! -f "$file" ]] || ! grep -Fq "$original" "$file"; then
    echo "Ubuntu EC2 archive not present; keep runner defaults"
    exit 0
fi
probe() {
    local uri="$1" result speed
    if ! result=$(curl --silent --show-error --fail --location --connect-timeout 5 --max-time 15 \
        --range 0-524287 --output /dev/null --write-out '%{speed_download} %{size_download}' \
        "$uri/dists/noble-updates/main/binary-amd64/Packages.xz"); then
        echo 0
        return
    fi
    # Require an actual 512 KiB transfer (or full object if range ignored).
    speed=$(awk '{if ($2>=524288) printf "%.0f", $1; else print 0}' <<<"$result")
    echo "$speed"
}
baseline=$(probe "$original")
best="$original"
best_rate=$baseline
echo "Ubuntu mirror probe $original B/s=$baseline"
for candidate in http://archive.ubuntu.com/ubuntu http://azure.archive.ubuntu.com/ubuntu; do
    rate=$(probe "$candidate")
    echo "Ubuntu mirror probe $candidate B/s=$rate"
    if (( rate>best_rate )); then best="$candidate"; best_rate=$rate; fi
done
if [[ "$best" != "$original" ]] && (( best_rate>=500000 && best_rate*2>=baseline*3 )); then
    # Replace only the exact configured archive URI; preserve suites,
    # components, Signed-By and any unrelated security or ROS sources.
    sudo sed -i "s|http://us-west-2\.ec2\.archive\.ubuntu\.com/ubuntu|$best|g" "$file"
    echo "Ubuntu mirror selected $best B/s=$best_rate"
else
    echo "No sufficiently faster reachable official mirror; keep $original"
fi
