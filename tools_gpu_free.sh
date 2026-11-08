#!/bin/bash
# Refuse to start GPU work that would crowd someone else out. Takes the GiB needed; prints the index
# of a GPU with that much free and nobody else's process on it, or exits non-zero.
need=${1:-16}
nvidia-smi --query-gpu=index,memory.free --format=csv,noheader,nounits | while read -r i free; do
  i=${i%,}; others=0
  for p in $(nvidia-smi -i "$i" --query-compute-apps=pid --format=csv,noheader 2>/dev/null); do
    [ "$(ps -o user= -p "$p" 2>/dev/null)" != "$(whoami)" ] && others=1
  done
  if [ "$others" = "0" ] && [ "$free" -ge $((need*1024)) ]; then echo "$i"; exit 0; fi
done
