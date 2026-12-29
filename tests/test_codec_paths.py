"""Tests for cross-platform codec path discovery, validation, and selection."""
from __future__ import annotations

import unittest

from collector.sdk import list_encode_paths, list_preview_decode_paths
from collector.storage.config import ReferenceConfig


class CodecPathsTests(unittest.TestCase):
    def test_reference_config_encoder_path_validation(self) -> None:
        cfg = ReferenceConfig.parse()
        self.assertEqual(cfg.encoder_path, 'auto')
        cfg_rkmpp = ReferenceConfig.parse({'encoder_path': 'RKMPP'})
        self.assertEqual(cfg_rkmpp.encoder_path, 'rkmpp')
        cfg_sw = ReferenceConfig.parse({'encoder_path': 'libx264'})
        self.assertEqual(cfg_sw.encoder_path, 'libx264')
        for bad in ('', '   ', '/usr/bin/ffmpeg', 'C:\\ffmpeg.exe', 'a b'):
            with self.assertRaisesRegex(ValueError, 'encoder_path'):
                ReferenceConfig.parse({'encoder_path': bad})

    def test_list_encode_and_preview_paths_structure(self) -> None:
        enc = list_encode_paths(force_refresh=True)
        self.assertEqual(enc['options'][0]['id'], 'auto')
        ids = [o['id'] for o in enc['options']]
        self.assertIn(enc['recommended'], ids)
        self.assertIn('libx264', ids)

        dec = list_preview_decode_paths(force_refresh=True)
        self.assertEqual(dec['options'][0]['id'], 'auto')
        d_ids = [o['id'] for o in dec['options']]
        self.assertIn(dec['recommended'], d_ids)
        self.assertIn('software', d_ids)


if __name__ == '__main__':
    unittest.main()
