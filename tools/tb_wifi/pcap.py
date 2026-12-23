"""Read ns-3.40 Wi-Fi monitor captures. Only the study's radiotap fields,
unfragmented QoS TCP data, normal ACK and compressed Block Ack are decoded.
"""
import socket
from struct import Struct, unpack_from


GLOBAL = Struct('<IHHIIII')
RECORD = Struct('<IIII')
RADIO = Struct('<BBHI')
AMPDU = 1 << 20
VHT = 1 << 21


def replay(path):
    """Decode the actual short worker input, including empty steps."""
    pair,position = Struct('!QI'), Struct('!9d')
    with path.open('rb') as data:
        while entry := data.read(pair.size):
            target,n = pair.unpack(entry)
            xyz = position.unpack(data.read(position.size))
            batch = []
            for _ in range(n):
                t,size = pair.unpack(data.read(pair.size))
                packet = data.read(size)
                if len(packet)!=size:
                    raise ValueError('Truncated replay')
                batch.append((t,packet))
            yield target,xyz,batch


def decode(frame):
    version,_,end,bits = RADIO.unpack_from(frame)
    if version or bits & ~(0x6f|AMPDU|VHT) or bits & 0xb != 0xb or end>len(frame):
        raise ValueError('Unexpected ns-3 radiotap fields')
    # TSFT (8 bytes), flags, optional legacy rate and 16-bit aligned channel.
    freq = unpack_from('<H',frame,18)[0]
    offset = 22
    row = dict(freq_mhz=freq,rx=bool(bits & 32))
    if row['rx']:
        row['signal_dbm'],row['noise_dbm'] = unpack_from('bb',frame,offset)
        offset += 2
    if bits & AMPDU:
        offset = (offset+3) & ~3
        row['ampdu'] = unpack_from('<I',frame,offset)[0]
        offset += 8
    if bits & VHT:
        _,flags,width,mcs_nss = unpack_from('<HBBB',frame,offset)
        row.update(mcs=mcs_nss>>4,nss=mcs_nss&15,width_mhz={0:20,1:40,4:80,11:160}[width],
                   gi_ns=400 if flags & 4 else 800)
        offset += 12
    if offset!=end or not frame[16]&16:
        raise ValueError('Radiotap length or FCS flag mismatch')
    # ns-3 removes the A-MPDU delimiter before writing a radiotap record.
    m = frame[end:]
    fc = unpack_from('<H',m)[0]
    row['mac_dst'] = m[4:10].hex(':')
    kind = fc & 0xfc
    if kind==0xd4:
        return dict(row,kind='ack')
    if kind==0x94:
        control,start = unpack_from('<HH',m,16)
        if control & 0xe != 4 or len(m)!=32:
            raise ValueError('Expected single TID compressed Block Ack')
        return dict(row,kind='block_ack',mac_src=m[10:16].hex(':'),tid=control>>12,
                    start=start>>4,bitmap=m[20:28].hex())
    if kind not in (0x08,0x88):
        return None
    maclen = 26 if kind==0x88 else 24
    sc = unpack_from('<H',m,22)[0]
    if fc&0x4400 or fc&0x300==0x300 or sc&15 or (maclen==26 and m[24]&0x80):
        raise ValueError('Unexpected protection, WDS, fragmentation or A-MSDU')
    if m[maclen:maclen+8] != b'\xaa\xaa\x03\0\0\0\x08\x00':
        return None
    ip = m[maclen+8:]
    if ip[9]!=6:
        return None
    total,ipid,frag = unpack_from('!HHH',ip,2)
    ihl = (ip[0]&15)*4
    if ip[0]>>4!=4 or ihl<20 or frag&0x3fff or total>1500 or not 4<=len(ip)-total<=7:
        raise ValueError('Invalid or fragmented Wi-Fi IPv4 packet')
    sport,dport,seq,ack = unpack_from('!HHII',ip,ihl)
    header = (ip[ihl+12]>>4)*4
    if header<20 or ihl+header>total:
        raise ValueError('Bad TCP data offset')
    return dict(row,kind='tcp',mac_src=m[10:16].hex(':'),mac_seq=sc>>4,retry=int(bool(fc&0x800)),
                tid=m[24]&15 if maclen==26 else -1,ip_src=socket.inet_ntoa(ip[12:16]),
                ip_dst=socket.inet_ntoa(ip[16:20]),ip_id=ipid,sport=sport,dport=dport,
                tcp_seq=seq,tcp_ack=ack,flags=ip[ihl+13],payload=ip[ihl+header:total])


def packets(path):
    with path.open('rb') as stream:
        magic,major,minor,_,_,snap,dlt = GLOBAL.unpack(stream.read(GLOBAL.size))
        if (magic,major,minor,dlt)!=(0xa1b2c3d4,2,4,127):
            raise ValueError(f'{path}: expected microsecond DLT_IEEE802_11_RADIO')
        index = 0
        while header := stream.read(RECORD.size):
            index += 1
            sec,us,cap,size = RECORD.unpack(header)
            if not cap==size<=snap:
                raise ValueError('Truncated radio capture')
            frame = stream.read(cap)
            if len(frame)!=cap:
                raise ValueError('Truncated radio packet')
            row = decode(frame)
            if row:
                row.update(record=index,ns=(sec*1_000_000+us)*1000)
                yield row


def stream(packets,src,dst,seq,expected):
    """Verify every overlapping byte, including any duplicates on retries."""
    pieces = []
    end = seq+len(expected)
    covered = seq
    for r in packets:
        if r['kind']!='tcp' or (r['sport'],r['dport'])!=(src,dst) or not r['payload']:
            continue
        start = r['tcp_seq']
        lo,hi = max(seq,start),min(end,start+len(r['payload']))
        if lo>=hi:
            continue
        if r['payload'][lo-start:hi-start]!=expected[lo-seq:hi-seq]:
            raise ValueError(f"TCP stream conflicts with MR3 in record {r['record']}")
        pieces.append((lo,hi,r))
    for lo,hi,_ in sorted(pieces,key=lambda p:p[0]):
        if lo>covered:
            break
        covered = max(covered,hi)
    if covered!=end:
        raise ValueError(f'Missing TCP bytes from {covered} through {end-1}')
    return [p[2] for p in pieces]


def mac_ack(packets,data):
    """Use the receiver's capture. The immediate reply follows one 16 µs SIFS."""
    for r in packets:
        if r['rx'] or r['mac_dst']!=data['mac_src'] or r['ns']-data['ns']!=16_000:
            continue
        if r['kind']=='ack':
            return r
        if r['kind']=='block_ack' and r['mac_src']==data['mac_dst'] and r['tid']==data['tid']:
            bit = (data['mac_seq']-r['start'])%4096
            if bit<64 and (bytes.fromhex(r['bitmap'])[bit//8] >> (bit%8)) & 1:
                return r
    return None
