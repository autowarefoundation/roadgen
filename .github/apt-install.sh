#!/usr/bin/env bash
# Installs packages, and tries again when the mirror stops answering: apt waits for one
# that is there and says nothing for as long as the job may take.
set -u
for attempt in 1 2 3; do
  if sudo timeout -k 10 180 apt-get -o Acquire::Retries=3 -o Acquire::http::Timeout=30 update &&
    sudo timeout -k 10 300 apt-get -o Acquire::Retries=3 -o Acquire::http::Timeout=30 \
      install -y --no-install-recommends "$@"; then
    exit 0
  fi
  echo "attempt $attempt did not come to an end" >&2
  # What was cut off in the middle.
  sudo dpkg --configure -a
done
exit 1
