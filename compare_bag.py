#!/usr/bin/env python3
"""Compare MCAP files: size, compression, time range and message count per topic.
Usage: python3 compare_bags.py file1.mcap file2.mcap ..."""
import os
import sys
from collections import Counter

from mcap.reader import make_reader

for path in sys.argv[1:]:
    with open(path, "rb") as f:
        s = make_reader(f).get_summary()
    st = s.statistics
    comp = Counter(ci.compression or "none" for ci in s.chunk_indexes)
    raw = sum(ci.uncompressed_size for ci in s.chunk_indexes)
    packed = sum(ci.compressed_size for ci in s.chunk_indexes)
    print(f"\n{path}")
    print(f"  file size     : {os.path.getsize(path) / 1e6:8.1f} MB")
    print(f"  chunks        : {dict(comp)}, {raw / 1e6:.1f} MB raw -> {packed / 1e6:.1f} MB stored")
    print(f"  time range    : {(st.message_end_time - st.message_start_time) / 1e9:.1f} s")
    print(f"  messages      : {st.message_count}")
    for cid, n in sorted(st.channel_message_counts.items(), key=lambda kv: s.channels[kv[0]].topic):
        print(f"    {s.channels[cid].topic:35s} {n:8d}")
