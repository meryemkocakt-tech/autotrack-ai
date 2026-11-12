"""Extract camera frames from a rosbag2 .db3 file as JPEG images (no ROS needed)."""
import argparse
import sqlite3
from pathlib import Path

import numpy as np
from PIL import Image
from rosbags.typesys import Stores, get_typestore

parser = argparse.ArgumentParser()
parser.add_argument("db3", help="path to the .db3 file")
parser.add_argument("-o", "--out", default="frames", help="output folder")
parser.add_argument("--topic", default="/zed2/zed_node/rgb/image_rect_color")
parser.add_argument("--interval", type=float, default=0.5, help="seconds between saved frames")
args = parser.parse_args()

out = Path(args.out)
out.mkdir(parents=True, exist_ok=True)
typestore = get_typestore(Stores.ROS2_FOXY)
con = sqlite3.connect(f"file:{args.db3}?immutable=1", uri=True)

row = con.execute("SELECT id, type FROM topics WHERE name = ?", (args.topic,)).fetchone()
if row is None:
    print("Topic not found. Available topics:")
    for name, in con.execute("SELECT name FROM topics"):
        print("  ", name)
    raise SystemExit(1)
topic_id, msg_type = row

rows = con.execute(
    "SELECT id, timestamp FROM messages WHERE topic_id = ? ORDER BY timestamp", (topic_id,)
).fetchall()
t0 = rows[0][1]
keep, last = [], None
for msg_id, t in rows:
    if last is None or (t - last) / 1e9 >= args.interval:
        keep.append((msg_id, t))
        last = t
print(f"{len(rows)} camera messages, saving {len(keep)} frames to {out}")

for i, (msg_id, t) in enumerate(keep):
    data = con.execute("SELECT data FROM messages WHERE id = ?", (msg_id,)).fetchone()[0]
    msg = typestore.deserialize_cdr(data, msg_type)
    channels = msg.step // msg.width
    buf = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    img = buf[:, : msg.width * channels].reshape(msg.height, msg.width, channels)
    enc = msg.encoding.lower()
    if channels == 1:
        pil = Image.fromarray(img[:, :, 0])
    elif enc.startswith("bgr"):
        pil = Image.fromarray(np.ascontiguousarray(img[:, :, [2, 1, 0]]))
    else:
        pil = Image.fromarray(np.ascontiguousarray(img[:, :, :3]))
    pil.save(out / f"frame_{i:05d}_t{(t - t0) / 1e9:07.2f}s.jpg", quality=90)
    if (i + 1) % 50 == 0:
        print(f"  {i + 1}/{len(keep)}")

print("Done.")
