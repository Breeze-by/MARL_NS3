"""Keep consecutive shared maps through both DDS hops after ns-3 delivery."""
from pathlib import Path
from shutil import copy2

from tools.tb_hold.__main__ import update


def install(task):
    """Apply after the Light/hold overlays, before source sealing."""
    comm = task/'comm'
    dst = task/'rosorin'
    copy2(Path(__file__),dst/'relay_fix.py')
    # Match the existing HQ map history. This only queues real link_map samples.
    # The Nav2-facing map, masks, source stamps and checks remain unchanged.
    site = 'def install_profile(source, receipt):'
    update(comm/'transport_qos.py', [(site, '''LINK_MAP = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                      reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


''' + site)])
    site = '    with patch.object(transport,'
    update(dst/'radio_gateway.py', [(site, '''    from tools.tb_t98.transport_qos import LINK_MAP
    sys.path.insert(1, str(radio.ROOT/'net01'))
    import topic_wire
    default_qos = topic_wire.qos

    def link_qos(spec):
        if spec['topic'].endswith('/shared_navigation/link_map'):
            return LINK_MAP
        return default_qos(spec)

    with patch.object(topic_wire,'qos',link_qos), patch.object(transport,''')])
    site = 'from tools.tb_t98.transport_qos import '
    update(comm/'ports.py', [
        (site, site + 'LINK_MAP, '),
        ("'shared_navigation/link_map': (OccupancyGrid, LATCHED)",
         "'shared_navigation/link_map': (OccupancyGrid, LINK_MAP)")])
    update(comm/'map_identity.py', [
        ('        return create(typ,topic,receive,qos)',
         '''        from tools.tb_t98.transport_qos import LINK_MAP
        return create(typ,topic,receive,LINK_MAP)''')])
