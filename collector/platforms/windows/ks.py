"""Bind the unchanged vendor KS tool to one exact Windows camera path."""
import argparse
import importlib.util
import json
import sys


def device_key(value):
    return value.casefold().replace('@device:pnp:', '').replace('@device_pnp_', '')


def load_vendor(path):
    from pathlib import Path
    parent = str(Path(path).resolve().parent)
    if parent not in sys.path:
        sys.path.insert(0, parent)
    spec = importlib.util.spec_from_file_location('collector_yctc_vendor', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def main():
    sys.stdout.reconfigure(encoding='utf-8')
    sys.stderr.reconfigure(encoding='utf-8')
    parser = argparse.ArgumentParser()
    parser.add_argument('--sdk-script', required=True)
    parser.add_argument('--device', required=True)
    options, query = parser.parse_known_args()
    vendor = load_vendor(options.sdk_script)
    args = vendor.build_arg_parser().parse_args(['--backend', 'windows-ks', *query])
    vendor.validate_args(args)
    backend = vendor.build_backend(args)
    try:
        entries = backend.list_targets()
        matches = [i for i, entry in enumerate(entries)
                   if entry.get('xu_supported') and device_key(entry['device_path']) == device_key(options.device)]
        if len(matches) != 1:
            raise vendor.UvcXuError(f'exact camera path matched {len(matches)} supported KS nodes')
        args.index = matches[0]
    finally:
        backend.close()
    result, code = vendor.run_device_operation(args, vendor.determine_operation(args))
    print(json.dumps(result, ensure_ascii=False))
    return code


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except Exception as exc:
        print(str(exc), file=sys.stderr)
        raise SystemExit(1)
