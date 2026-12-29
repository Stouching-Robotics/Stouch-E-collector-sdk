"""Record UMI through collector.sdk; choose software/hardware with a profile."""
import argparse
import signal
import threading

from collector.sdk import record


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile', default='profiles/umi1_software.json')
    parser.add_argument('--seconds', type=float, default=10)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    cancel = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: cancel.set())
    manifest = record(args.profile, args.output, duration_s=args.seconds, cancel=cancel)
    sync = manifest.get('software_sync', {})
    print(manifest['status'], sync.get('status'))
    for stream, summary in sync.get('pairing_delta_ms', {}).items():
        print(f"[estimated sync_ns pairing] {stream}: max_abs={summary['max_abs_ms']} ms")
    return 0 if manifest['status'] == 'complete' else 1


if __name__ == '__main__':
    raise SystemExit(main())
