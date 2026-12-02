# Copyright (C) 2026 Open Source Robotics Foundation
# SPDX-License-Identifier: Apache-2.0
"""Focused external consumer; not the full upstream ServerConfigTest suite.

Run only after a genuine extension build/install has placed gz.sim on PYTHONPATH.
The selected upstream method body is unchanged; the complete original is retained
in ../fixtures/server_TEST.py with its original unsupported API imports.
"""
import unittest
from gz.sim import Server, ServerConfig


class ServerConfigTest(unittest.TestCase):
    def test_set_sdf_string(self):
        config = ServerConfig()
        sdf_string = '''\
            <sdf version="1.6">
                <world name="empty_world"/>
            </sdf>
            '''
        config.set_sdf_string(sdf_string)
        self.assertEqual(sdf_string, config.sdf_string())
        self.assertEqual(config.sdf_file(), '')
        server = Server(config)
        server.run(True, 1, False)
        self.assertTrue(server.has_entity("empty_world", 0))


if __name__ == "__main__":
    unittest.main()
