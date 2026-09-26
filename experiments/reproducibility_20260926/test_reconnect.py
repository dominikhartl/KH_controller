import tempfile,unittest
from pathlib import Path
from unittest.mock import patch
import websocket
from resume_remaining import ReconnectingCollector
from run_experiment import Collector

class Tests(unittest.TestCase):
    def test_disconnect_reconnects_without_resending_or_resetting_uptime(self):
        with tempfile.TemporaryDirectory() as d:
            c=ReconnectingCollector('unused',Path(d));c.last_uptime=100
            with patch.object(Collector,'receive',side_effect=websocket.WebSocketConnectionClosedException('lost')), patch.object(c,'connect') as connect, patch.object(c,'send_once') as send:
                self.assertIsNone(c.receive());connect.assert_called_once();send.assert_not_called();self.assertEqual(c.last_uptime,100)
            c.close()
    def test_reboot_is_fatal_not_reconnected(self):
        with tempfile.TemporaryDirectory() as d:
            c=ReconnectingCollector('unused',Path(d))
            with patch.object(Collector,'receive',side_effect=RuntimeError('reboot')), patch.object(c,'connect') as connect:
                with self.assertRaises(RuntimeError):c.receive()
                connect.assert_not_called()
            c.close()
    def test_reconnect_is_bounded(self):
        with tempfile.TemporaryDirectory() as d:
            c=ReconnectingCollector('unused',Path(d))
            with patch.object(Collector,'receive',side_effect=ConnectionError('lost')),patch.object(c,'connect',side_effect=OSError('offline')) as connect,patch.object(c,'send_once') as send,patch('resume_remaining.time.sleep'):
                with self.assertRaises(ConnectionError):c.receive()
                self.assertEqual(connect.call_count,6);send.assert_not_called()
            c.close()
if __name__=='__main__':unittest.main()
