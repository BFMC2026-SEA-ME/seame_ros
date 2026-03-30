#!/usr/bin/env bash
set -euo pipefail

TOPIC_FILE="${1:-topics.txt}"
QOS_FILE="${2:-qos.yaml}"
OUTPUT_DIR="${3:-my_bag}"

mapfile -t TOPICS < <(grep -v '^\s*$' "$TOPIC_FILE" | grep -v '^\s*#')

if [ ${#TOPICS[@]} -eq 0 ]; then
  echo "No topics found in $TOPIC_FILE"
  exit 1
fi

ros2 bag record \
  "${TOPICS[@]}" \
  --qos-profile-overrides-path "$QOS_FILE" \
  -o "$OUTPUT_DIR"