"""Every production upload environment must run the fail-closed backup hook."""
import configparser
import pathlib
import unittest

class PreservationConfigTests(unittest.TestCase):
    def test_serial_and_ota_preserve_history(self):
        config = configparser.ConfigParser(interpolation=None)
        config.read(pathlib.Path(__file__).resolve().parents[2] / 'platformio.ini')
        for name in ('env:serial', 'env:ota'):
            section = config[name]
            scripts = section.get('extra_scripts', config[section['extends']].get('extra_scripts', ''))
            self.assertIn('save_history.py', scripts, name)

if __name__ == '__main__': unittest.main()
