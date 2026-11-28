import http.client
import threading
import unittest
from functools import partial
from http.server import HTTPServer

from fake_command_server import StatusHandler


class FakeCommandServerTests(unittest.TestCase):
    def test_every_method_and_path_receive_the_configured_status_and_empty_body(self):
        requests = [
            ("GET", "/state", None),
            ("POST", "/auto", "{}"),
            ("HEAD", "/anything", None),
            ("CUSTOM", "/arbitrary", None),
        ]
        for status in (204, 404, 501):
            handler = partial(StatusHandler, status=status)
            with HTTPServer(("127.0.0.1", 0), handler) as server:
                thread = threading.Thread(target=server.serve_forever)
                thread.start()
                try:
                    for method, path, body in requests:
                        with self.subTest(status=status, method=method, path=path):
                            connection = http.client.HTTPConnection(*server.server_address, timeout=5)
                            try:
                                connection.request(method, path, body)
                                response = connection.getresponse()
                                self.assertEqual((response.status, response.read()), (status, b""))
                            finally:
                                connection.close()
                finally:
                    server.shutdown()
                    thread.join()
