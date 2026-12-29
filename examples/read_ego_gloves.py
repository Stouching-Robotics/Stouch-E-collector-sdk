"""Read synchronized camera/pressure/IMU packets without running capture."""
import argparse
from collector.sdk import Episode
parser=argparse.ArgumentParser()
parser.add_argument('episode')
args=parser.parse_args()
for frame in Episode(args.episode).frames():
    # Raw H.264 and sensor bytes remain in Packet.payload.
    print(frame.camera.trigger_id,frame.camera.sync_ns,
          {name: None if packet is None else (packet.seq,frame.delta_ns[name]/1e6)
           for name,packet in frame.samples.items()})
