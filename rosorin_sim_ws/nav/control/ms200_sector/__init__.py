"""Select the 45 physical ray MS200 plugin on a generated SDF sensor."""
from xml.etree import ElementTree as ET


def apply(sensor, noise_seed=None):
    sensor.find('ray/scan/horizontal/samples').text = '45'
    plugin = sensor.find('plugin')
    plugin.set('filename', '/media/nav/control/ms200_sector/build/librosorin_sector_lidar.so')
    if noise_seed is not None:
        seed = plugin.find('noise_seed')
        if seed is None:
            seed = ET.SubElement(plugin, 'noise_seed')
        seed.text = str(noise_seed)
