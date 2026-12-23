// MR3/1 link for one synchronized Waffle order. ns-3.40, simulation time.
// The controller supplies a horizon and the source bytes. Only Socket::Recv
// bytes are ever sent back to the controller. Channel zero stays on localhost.
#include <ns3/core-module.h>
#include <ns3/internet-module.h>
#include <ns3/mobility-module.h>
#include <ns3/network-module.h>
#include <ns3/propagation-module.h>
#include <ns3/wifi-module.h>
#include <zlib.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <csignal>
#include <cstring>
#include <deque>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

using namespace ns3;
namespace {
using Bytes = std::vector<uint8_t>;
constexpr int64_t SEC=1000000000LL, START=20*SEC, OFFSET=2*SEC;
constexpr size_t HEADER=58, MAX_FRAME=HEADER+4194304;
constexpr int N=5, PEERS=3;
constexpr uint16_t CLIENT=21000, SERVER=22000;
constexpr int64_t TRACE_FIRST=24950000000LL, REPLAY_LAST=26100000000LL;
constexpr double REF=46.78453768787386, POWER=16;
std::string mode, path;
uint32_t seed, session;
int mcs=7;
double loadMbps=0, lossDb=0;
bool replaying=false, outage=false, draining=false, ending=false;
uint64_t framesIn=0, framesOut=0, bytesIn=0, bytesOut=0, udpSent=0, udpReceived=0;
int64_t traceLast=26500000000LL, drainAt=-1;
std::ofstream trace, ledger, replay;
std::array<Ptr<MobilityModel>,N> positions;
std::array<Mac48Address,N> macs;
Ptr<MatrixPropagationLossModel> attenuation;
Ptr<ConstantSpeedPropagationDelayModel> propagation;
Ptr<Socket> noiseSource, noiseSink;
std::array<Ptr<PcapFileWrapper>,N> pcap;
std::array<uint64_t,N> currentPpdu{};
uint64_t ppduNumber=0;

void require(bool ok,const std::string& message) {
    if (!ok) throw std::runtime_error(message);
}
int64_t now() { return Simulator::Now().GetNanoSeconds()-OFFSET; }
bool tracing() { return now()>=TRACE_FIRST && now()<traceLast; }
void flushTicks(int64_t horizon);
int64_t nextTick=START+10000000;
bool study() {
    if (draining || now()<START) return false;
    if (now()>=nextTick) flushTicks(now());
    return true;
}

uint64_t net(const uint8_t* p, int n) {
    uint64_t result=0;
    while(n--) result=(result<<8)|*p++;
    return result;
}
void input(uint8_t* p, size_t n) {
    std::cin.read(reinterpret_cast<char*>(p),n);
    require(bool(std::cin),"Unexpected end of input");
}
void writeBytes(std::ostream& s,const uint8_t* p,size_t n) {
    s.write(reinterpret_cast<const char*>(p),n);
}
void header(uint64_t time,uint32_t n) {
    uint8_t buf[12];
    for (int i=7;i>=0;--i,time>>=8) buf[i]=time;
    for (int i=11;i>=8;--i,n>>=8) buf[i]=n;
    writeBytes(std::cout,buf,sizeof(buf));
}

struct Counts {
    uint64_t tx_ppdu=0,tx_air_ns=0,data_mpdu=0,retries=0,acked=0,mac_drop=0,
        phy_rx_drop=0,phy_tx_drop=0,cw_draws=0,max_queue=0,mac_enqueued=0,
        mac_tx=0,mac_rx=0,tcp_retx=0,rx_signal_n=0,rx_inbound_bytes=0;
    double rx_signal_sum_dbm=0,rx_noise_sum_dbm=0;
};
std::array<Counts,N> stats;
std::array<Ptr<WifiMacQueue>,N> queues;
std::array<uint64_t,N> backoffs{};
std::array<int64_t,N> lastBackoff{};
std::array<uint32_t,N> lastCw{};
std::array<uint32_t,N> dropRetry{},dropExpired{};
std::array<bool,N> associated{};
std::ofstream ticks;

void flushTicks(int64_t horizon) {
    while (nextTick<=horizon) {
        for(int i=0;i<N;++i){
            auto& s=stats[i];
            ticks<<nextTick<<','<<i<<','<<s.tx_ppdu<<','<<s.tx_air_ns<<','<<s.data_mpdu<<','
                 <<s.retries<<','<<s.acked<<','<<s.mac_drop<<','<<s.phy_rx_drop<<','
                 <<s.phy_tx_drop<<','<<s.cw_draws<<','<<s.max_queue<<','<<s.mac_enqueued
                 <<','<<s.mac_tx<<','<<s.mac_rx<<','<<s.tcp_retx<<','<<s.rx_signal_n
                 <<','<<s.rx_signal_sum_dbm<<','<<s.rx_noise_sum_dbm<<','
                 <<(i==4?udpSent:0)<<','<<(i==0?udpReceived:0)<<'\n';
        }
        nextTick+=10000000;
    }
}

// All packet keys below come from ns-3 trace arguments or parsed network
// headers. ppdu is a local trace index, not an on-air field.
struct Event {
    const char* name;
    int node;
    int64_t uid=-1,ipid=-1,sport=-1,dport=-1,seq=-1,ack=-1,size=-1,
        macseq=-1,frag=-1,retry=-1,tid=-1,ppdu=-1,psdu=-1,nmpdu=-1,
        duration=-1,width=-1,gi=-1,nss=-1;
    std::string src,dst,macsrc,macdst,modeName;
    double power=std::numeric_limits<double>::quiet_NaN(),noise=power;
    Event(const char* event,int i):name(event),node(i) {}
    void tcp(const TcpHeader& h,uint32_t bytes) {
        sport=h.GetSourcePort(); dport=h.GetDestinationPort();
        seq=h.GetSequenceNumber().GetValue(); ack=h.GetAckNumber().GetValue(); size=bytes;
    }
    template<class T> static std::string str(const T& value) {
        std::ostringstream s; s<<value; return s.str();
    }
    void ip(Ptr<Packet> p,bool llc) {
        uid=p->GetUid();
        if (llc) {
            LlcSnapHeader snap;
            if (p->GetSize()<8 || !p->RemoveHeader(snap) || snap.GetType()!=0x0800) return;
        }
        Ipv4Header h;
        if (p->GetSize()<20 || !p->RemoveHeader(h)) return;
        src=str(h.GetSource()); dst=str(h.GetDestination()); ipid=h.GetIdentification();
        if (h.GetProtocol()==6 && h.GetFragmentOffset()==0 && p->GetSize()>=20) {
            TcpHeader t;
            auto n=p->RemoveHeader(t);
            if (n && n<=h.GetPayloadSize()) tcp(t,h.GetPayloadSize()-n);
        }
    }
    void tx(WifiTxVector v) {
        modeName=v.GetMode().GetUniqueName(); width=v.GetChannelWidth();
        gi=v.GetGuardInterval(); nss=v.GetNss();
    }
    std::string wifi(const WifiMacHeader& h,Ptr<const Packet> payload) {
        uid=payload->GetUid();
        macdst=str(h.GetAddr1());
        if (!h.IsAck() && !h.IsCts()) macsrc=str(h.GetAddr2());
        if (h.IsData()) {
            macseq=h.GetSequenceNumber(); frag=h.GetFragmentNumber(); retry=h.IsRetry();
            if(h.IsQosData()) tid=h.GetQosTid();
            if(h.HasData()) ip(payload->Copy(),true);
        }
        if(h.IsBlockAck()) {
            CtrlBAckResponseHeader ba;
            payload->PeekHeader(ba);
            std::ostringstream s;
            s<<"BA:start="<<ba.GetStartingSequence()<<";bitmap="<<std::hex<<std::setfill('0');
            for (auto b:ba.GetBitmap()) s<<std::setw(2)<<unsigned(b);
            tid=ba.GetTidInfo();
            return s.str();
        }
        return h.GetTypeString();
    }
    void emit(const std::string& detail="") const {
        trace<<now()+OFFSET<<','<<now()<<','<<name<<','<<node<<','<<uid<<','
            <<ipid<<','<<src<<','<<dst<<','<<sport<<','<<dport<<','<<seq<<','<<ack<<','<<size<<','
            <<macsrc<<','<<macdst<<','<<macseq<<','<<frag<<','<<retry<<','<<tid<<','
            <<ppdu<<','<<psdu<<','<<nmpdu<<','<<duration<<','<<modeName<<','
            <<width<<','<<gi<<','<<nss<<',';
        if (std::isfinite(power)) trace<<power;
        trace<<',';
        if (std::isfinite(noise)) trace<<noise;
        trace<<','<<detail<<'\n';
    }
};

// Observe YansWifiChannel::Send's actual propagation calculation. This last
// observer is transparent. Loss and delay come from stock propagation models.
class ChannelWitness final : public PropagationLossModel {
    int64_t DoAssignStreams(int64_t) override {return 0;}
    double DoCalcRxPower(double rx,Ptr<MobilityModel> a,Ptr<MobilityModel> b) const override {
        if (tracing()) {
            int i=a->GetObject<Node>()->GetId(),j=b->GetObject<Node>()->GetId();
            Event e("Channel",i);
            e.ppdu=currentPpdu[i]; e.power=rx;
            std::ostringstream out;
            out<<std::setprecision(10)<<"dst="<<j<<";distance_m="<<a->GetDistanceFrom(b)
               <<";propagation_ns="<<propagation->GetDelay(a,b).GetNanoSeconds();
            e.emit(out.str());
        }
        return rx;
    }
};

void ipEvent(int i,const char* kind,Ptr<const Packet> p,Ptr<Ipv4>,uint32_t) {
    if(!tracing()) return;
    Event e(kind,i); e.ip(p->Copy(),false); e.emit();
}
void macEvent(int i,bool tx,Ptr<const Packet> p) {
    if (study()) ++(tx ? stats[i].mac_tx : stats[i].mac_rx);
    if (!tracing()) return;
    Event e(tx?"MacTx":"MacRx",i); e.ip(p->Copy(),true); e.emit();
}
void mpduEvent(int i,bool acked,Ptr<const WifiMpdu> p) {
    if (study() && p->GetHeader().HasData()) {
        auto& s=stats[i];
        if(acked) ++s.acked;
        else {
            ++s.mac_enqueued;
            s.max_queue=std::max<uint64_t>(s.max_queue,queues[i]->GetNPackets());
        }
    }
    if (tracing()) {
        Event e(acked?"AckedMpdu":"Enqueue",i);
        auto info=e.wifi(p->GetHeader(),p->GetPacket());
        e.emit(info);
    }
}
void macDrop(int i,WifiMacDropReason why,Ptr<const WifiMpdu> p) {
    if (study() && p->GetHeader().HasData()) {
        ++stats[i].mac_drop;
        if(why==WIFI_MAC_DROP_REACHED_RETRY_LIMIT) ++dropRetry[i];
        if(why==WIFI_MAC_DROP_EXPIRED_LIFETIME) ++dropExpired[i];
    }
    if (tracing()) {
        Event e("DroppedMpdu",i);
        e.wifi(p->GetHeader(),p->GetPacket());
        e.emit(std::to_string(int(why)));
    }
}
void draw(int i,bool backoff,uint32_t slots,uint8_t) {
    if(backoff) {
        lastBackoff[i]=now(); backoffs[i]=slots;
        if (study()) ++stats[i].cw_draws;
    } else lastCw[i]=slots;
    if (tracing()) Event(backoff?"BackoffTrace":"CwTrace",i).emit(std::to_string(slots));
}
void phyTx(int i,WifiConstPsduMap psdus,WifiTxVector v,double watts) {
    currentPpdu[i]=++ppduNumber;
    auto duration=WifiPhy::CalculateTxDuration(psdus,v,WIFI_PHY_BAND_5GHZ).GetNanoSeconds();
    for(auto& [sta,psdu]:psdus) for (auto& mpdu:*PeekPointer(psdu)) {
        const auto& h=mpdu->GetHeader();
        if (study() && h.HasData()) {
            ++stats[i].data_mpdu;
            stats[i].retries+=h.IsRetry();
        }
        if (!tracing()) continue;
        Event e("PhyTxPsduBegin",i);
        e.tx(v); e.power=10*std::log10(watts*1000);
        e.ppdu=ppduNumber; e.psdu=psdu->GetSize();
        e.nmpdu=psdu->GetNMpdus(); e.duration=duration;
        std::string detail=e.wifi(h,mpdu->GetPacket());
        if(h.HasData()) {
            detail+=";be_cw="+std::to_string(lastCw[i])+";be_last_draw="+
                std::to_string(backoffs[i])+";be_draw_g_ns="+std::to_string(lastBackoff[i]);
        }
        e.emit(detail);
    }
}
void phyState(int i,Time start,Time duration,WifiPhyState state) {
    if (state!=WifiPhyState::TX) return;
    require(start==Simulator::Now(),"Unexpected PHY TX timestamp");
    if(study()){++stats[i].tx_ppdu;stats[i].tx_air_ns+=duration.GetNanoSeconds();}
    if(tracing()) {
        Event row("PhyStateTx",i);row.ppdu=currentPpdu[i];
        row.duration=duration.GetNanoSeconds();row.emit();
    }
}
void phyFrame(int i,const char* event,Ptr<const Packet> p,double signal=NAN) {
    if (!tracing()) return;
    auto body=p->Copy();
    WifiMacHeader h; body->RemoveHeader(h);
    if (h.GetAddr1()!=macs[i] && !h.GetAddr1().IsGroup() && event[3]!='T') return;
    Event e(event,i);
    if (event[3]=='T') e.ppdu=currentPpdu[i];
    e.power=signal;
    auto detail=e.wifi(h,body);
    e.emit(detail);
}
void phyEnd(int i,bool tx,Ptr<const Packet> p) {
    phyFrame(i,tx?"PhyTxEnd":"PhyRxEnd",p);
}
void phyBegin(int i,Ptr<const Packet> p,RxPowerWattPerChannelBand) {
    phyFrame(i,"PhyRxBegin",p);
}
void phyDrop(int i,Ptr<const Packet> p,WifiPhyRxfailureReason why) {
    if (!tracing() && !study()) return;
    WifiMacHeader h;
    p->PeekHeader(h);
    if (h.GetAddr1()!=macs[i]) return;
    if(study()) ++stats[i].phy_rx_drop;
    if(tracing()) {
        auto body=p->Copy();body->RemoveHeader(h);
        Event e("PhyRxDrop",i);e.wifi(h,body);e.emit(std::to_string(int(why)));
    }
}
void txDrop(int i,Ptr<const Packet>) {if(study()) ++stats[i].phy_tx_drop;}

struct Capture : YansWifiPhyHelper {
    static void send(int i,Ptr<const Packet> packet,uint16_t freq,WifiTxVector v,MpduInfo m,uint16_t sta) {
        if(tracing()) PcapSniffTxEvent(pcap[i],packet,freq,v,m,sta);
    }
    static void receive(int i,Ptr<const Packet> p,uint16_t freq,WifiTxVector v,MpduInfo m,
                        SignalNoiseDbm power,uint16_t sta) {
        if (!tracing() && !study()) return;
        auto frame=p->Copy();
        if (v.IsAggregation()) {
            AmpduSubframeHeader sub;
            frame->RemoveHeader(sub);
        }
        WifiMacHeader h;
        frame->RemoveHeader(h);
        if(h.GetAddr1()!=macs[i] && !h.GetAddr1().IsGroup()) return;
        if(study() && h.HasData()) {
            stats[i].rx_signal_n++;
            stats[i].rx_signal_sum_dbm+=power.signal;
            stats[i].rx_noise_sum_dbm+=power.noise;
            stats[i].rx_inbound_bytes+=frame->GetSize();
        }
        if(!tracing()) return;
        PcapSniffRxEvent(pcap[i],p,freq,v,m,power,sta);
        Event e("MonitorSnifferRx",i);
        e.tx(v); e.power=power.signal; e.noise=power.noise;
        auto detail=e.wifi(h,frame);
        e.emit(detail);
    }
};

struct Meta {
    uint64_t id,seq;
    int flow,src,dst,channel;
    uint32_t bytes;
    explicit Meta(const uint8_t* p):
        id(net(p+14,8)),seq(net(p+22,8)),flow(net(p+12,2)),src(p[6]),dst(p[7]),channel(p[5]),
        bytes(net(p+54,4)+HEADER) {
        require(!std::memcmp(p,"MR3G",4) && p[4]==1 && net(p+8,4)==session &&
                bytes>HEADER && bytes<=MAX_FRAME,"Bad MR3 frame");
        require(channel<=PEERS && ((channel==0 && src==0 && dst==1 && (flow==89 || flow==95)) ||
                (channel!=0 && ((src==channel && dst==0)||(src==0 && dst==channel)))),
                "Bad channel or route");
    }
};
struct Pending {
    int64_t capture,write=-1;
    uint32_t first,crc;
};
struct Offer {
    uint64_t id;
    Bytes body;
    size_t offset=0;
};
struct Endpoint {
    Ptr<Socket> socket;
    int node=0,channel=0;
    bool connected=false,pumping=false;
    uint64_t nextSeq=0,readSeq=0;
    uint32_t first=0,high=0;
    uint64_t total=0;
    std::deque<Offer> send;
    Bytes incoming;
};
struct Delivery {int64_t time;Bytes body;};
std::vector<Delivery> replies;
std::array<Endpoint,4> clients,servers;
std::array<Ptr<Socket>,4> listeners;
std::unordered_map<uint64_t,Pending> pending;
uint64_t lastId=0;

void tcpEvent(Endpoint* e,bool tx,Ptr<const Packet> p,const TcpHeader& h,Ptr<const TcpSocketBase>) {
    if(tx && p->GetSize()) {
        auto seq=h.GetSequenceNumber().GetValue();
        if (!e->high) require(seq==e->first,"Unexpected initial TCP sequence");
        if (study() && e->channel && seq<e->high) ++stats[e->node].tcp_retx;
        e->high=std::max(e->high,seq+p->GetSize());
    }
    if(tracing()){
        Event row(tx?"TcpTx":"TcpRx",e->node);
        row.uid=p->GetUid();row.tcp(h,p->GetSize());row.emit();
    }
}
void pump(Endpoint* e) {
    if(e->pumping || !e->connected) return;
    e->pumping=true;
    while (!e->send.empty()) {
        auto& f=e->send.front();
        auto n=std::min<size_t>(e->socket->GetTxAvailable(),f.body.size()-f.offset);
        if(!n) break;
        auto p=Create<Packet>(&f.body[f.offset],n);
        int k=e->socket->Send(p);
        require(k>0 && size_t(k)<=n,"TCP Send failed");
        if(!f.offset) {
            auto& item=pending.at(f.id); item.write=now();
            if(tracing()) {
                Event event("AppWrite",e->node);event.uid=p->GetUid();event.seq=item.first;
                event.size=f.body.size();event.emit(std::to_string(f.id));
            }
        }
        f.offset+=k;
        if(f.offset==f.body.size()) e->send.pop_front();
    }
    e->pumping=false;
}
void enqueue(std::shared_ptr<Bytes> bytes) {
    Meta h(bytes->data());
    Endpoint& e=h.src?servers[h.channel]:clients[h.channel];
    require(h.bytes==bytes->size() && h.id && h.seq && ((replaying && !lastId) || h.id==lastId+1) &&
            ((replaying && !e.nextSeq) || h.seq==e.nextSeq+1),"MR3 not in sequence");
    lastId=h.id; e.nextSeq=h.seq;
    auto start=e.first+e.total;
    require(start+h.bytes<(1ULL<<32),"4 GiB per direction exceeded");
    pending.emplace(h.id,Pending{now(),-1,uint32_t(start),
                    uint32_t(crc32(0,bytes->data(),bytes->size()))});
    ++framesIn; bytesIn+=h.bytes; e.total+=h.bytes;
    e.send.push_back({h.id,std::move(*bytes)});
    pump(&e);
}
void writable(Endpoint* e,Ptr<Socket>,uint32_t) {pump(e);}
void receive(Endpoint* e,Ptr<Socket> s) {
    auto& buffer=e->incoming;
    while(auto p=s->Recv()) {
        if(!p->GetSize()){require(ending,"TCP EOF");break;}
        size_t old=buffer.size(); buffer.resize(old+p->GetSize());
        p->CopyData(buffer.data()+old,p->GetSize());
        size_t consumed=0;
        while(buffer.size()-consumed>=HEADER) {
            auto data=buffer.data()+consumed;
            Meta h(data);
            if(buffer.size()-consumed < h.bytes) break;
            require(h.channel==e->channel && (h.channel==0 || h.dst==e->node) &&
                    ((replaying && !e->readSeq) || h.seq==e->readSeq+1),"Wrong TCP stream");
            e->readSeq=h.seq;
            const auto& item=pending.at(h.id);
            uint32_t crc=crc32(0,data,h.bytes);
            require(item.write>=item.capture && item.write<=now() && item.crc==crc,"Corrupt MR3 delivery");
            ledger<<h.id<<','<<h.flow<<','<<h.src<<','<<h.dst<<','<<h.channel<<','<<h.seq<<','
                  <<h.bytes<<','<<item.capture<<','<<item.write<<','<<now()<<','<<item.first<<','<<crc<<'\n';
            if(tracing()){
                Event event("AppRead",e->node);event.uid=p->GetUid();event.seq=item.first;
                event.size=h.bytes;event.emit(std::to_string(h.id));
            }
            replies.push_back({now(),Bytes(data,data+h.bytes)});
            pending.erase(h.id);
            ++framesOut; bytesOut+=h.bytes;
            consumed+=h.bytes;
        }
        buffer.erase(buffer.begin(),buffer.begin()+consumed);
    }
}
void closed(Ptr<Socket> s) {
    require(ending,"TCP closed unexpectedly, errno "+std::to_string(int(s->GetErrno())));
}
void attach(Endpoint* e) {
    auto s=e->socket;
    s->SetRecvCallback(MakeBoundCallback(&receive,e));
    s->SetSendCallback(MakeBoundCallback(&writable,e));
    s->SetCloseCallbacks(MakeCallback(&closed),MakeCallback(&closed));
    require(s->TraceConnectWithoutContext("Tx",MakeBoundCallback(&tcpEvent,e,true)) &&
            s->TraceConnectWithoutContext("Rx",MakeBoundCallback(&tcpEvent,e,false)),"TCP trace unavailable");
    e->connected=true;
    e->first=DynamicCast<TcpSocketBase>(s)->GetTxBuffer()->HeadSequence().GetValue();
}
void connected(Endpoint* e,Ptr<Socket>) {attach(e);}
bool allow(Ptr<Socket>,const Address&) {return true;}
void accepted(Endpoint* e,Ptr<Socket> s,const Address&) {
    require(!e->socket,"Unexpected additional peer");
    e->socket=s;attach(e);
}
void receiveNoise(Ptr<Socket> s) {while(auto p=s->Recv()) {if(study())++udpReceived;}}
void noise() {
    if(draining) return;
    flushTicks(now());
    if (noiseSource->Send(Create<Packet>(1200))>=0) ++udpSent;
    Simulator::Schedule(NanoSeconds(std::llround(1200.*8*1000/loadMbps)),noise);
}
void pathLoss(double db) {
    for (int i=1;i<=PEERS;++i) attenuation->SetLoss(positions[0],positions[i],db,true);
}
void association(int i,bool on,Mac48Address) {associated[i]=on;}

void setup() {
    RngSeedManager::SetSeed(seed);
    RngSeedManager::SetRun(1);
    Config::SetDefault("ns3::WifiMacQueue::MaxSize",QueueSizeValue(QueueSize("1024p")));
    Config::SetDefault("ns3::WifiMacQueue::MaxDelay",TimeValue(MilliSeconds(500)));
    Config::SetDefault("ns3::TcpSocket::SegmentSize",UintegerValue(1448));
    Config::SetDefault("ns3::TcpSocket::SndBufSize",UintegerValue(4194304));
    Config::SetDefault("ns3::TcpSocket::RcvBufSize",UintegerValue(4194304));
    Config::SetDefault("ns3::TcpSocket::TcpNoDelay",BooleanValue(true));
    Config::SetDefault("ns3::TcpSocket::DelAckTimeout",TimeValue(MilliSeconds(20)));
    Config::SetDefault("ns3::TcpSocketBase::MinRto",TimeValue(MilliSeconds(200)));
    Config::SetDefault("ns3::TcpL4Protocol::SocketType",TypeIdValue(TcpCubic::GetTypeId()));
    NodeContainer nodes;nodes.Create(N);
    MobilityHelper mobility;
    mobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");mobility.Install(nodes);
    for(int i=0;i<N;++i) positions[i]=nodes.Get(i)->GetObject<MobilityModel>();
    positions[0]->SetPosition(Vector(0,0,1.5));positions[4]->SetPosition(Vector(1.5,-1.5,1.0));
    for(int i=1;i<=PEERS;++i) positions[i]->SetPosition(Vector(i,0,0.15));
    auto loss=CreateObject<LogDistancePropagationLossModel>();
    loss->SetReference(1,REF);loss->SetPathLossExponent(2);
    attenuation=CreateObject<MatrixPropagationLossModel>();
    attenuation->SetDefaultLoss(0);
    loss->SetNext(attenuation);
    attenuation->SetNext(CreateObject<ChannelWitness>());
    propagation=CreateObject<ConstantSpeedPropagationDelayModel>();
    auto channel=CreateObject<YansWifiChannel>();
    channel->SetPropagationLossModel(loss);channel->SetPropagationDelayModel(propagation);
    YansWifiPhyHelper phy;
    phy.SetChannel(channel);phy.SetErrorRateModel("ns3::NistErrorRateModel");
    phy.Set("ChannelSettings",StringValue("{42, 80, BAND_5GHZ, 0}"));
    phy.Set("TxPowerStart",DoubleValue(POWER));phy.Set("TxPowerEnd",DoubleValue(POWER));
    phy.Set("RxNoiseFigure",DoubleValue(7));
    phy.Set("TxGain",DoubleValue(0));phy.Set("RxGain",DoubleValue(0));
    WifiHelper wifi;wifi.SetStandard(WIFI_STANDARD_80211ac);
    wifi.SetRemoteStationManager("ns3::ConstantRateWifiManager",
        "DataMode",StringValue("VhtMcs"+std::to_string(mcs)),
        "ControlMode",StringValue("OfdmRate6Mbps"),
        "NonUnicastMode",StringValue("OfdmRate6Mbps"),
        "MaxSsrc",UintegerValue(7),"MaxSlrc",UintegerValue(4),
        "FragmentationThreshold",UintegerValue(65535),"RtsCtsThreshold",UintegerValue(65535));
    WifiMacHelper mac; Ssid ssid("MR3-Waffle");
    mac.SetType("ns3::ApWifiMac","Ssid",SsidValue(ssid),"QosSupported",BooleanValue(true));
    auto devices=wifi.Install(phy,mac,nodes.Get(0));
    mac.SetType("ns3::StaWifiMac","Ssid",SsidValue(ssid),"ActiveProbing",BooleanValue(false),
                "QosSupported",BooleanValue(true));
    for(int i=1;i<N;++i) devices.Add(wifi.Install(phy,mac,nodes.Get(i)));
    wifi.AssignStreams(devices,11);
    InternetStackHelper stack; stack.Install(nodes);
    Ipv4AddressHelper ip;ip.SetBase("10.22.0.0","255.255.255.0");
    auto addresses=ip.Assign(devices);
    for(int i=0;i<N;++i) {
        auto device=DynamicCast<WifiNetDevice>(devices.Get(i));
        auto m=device->GetMac();auto ph=device->GetPhy();
        macs[i]=Mac48Address::ConvertFrom(device->GetAddress());
        auto be=m->GetQosTxop(AC_BE); queues[i]=be->GetWifiMacQueue();
        pcap[i]=PcapHelper().CreateFile(path+"/node"+std::to_string(i)+".pcap",
                                      std::ios::out,PcapHelper::DLT_IEEE802_11_RADIO);
        auto connect=[](auto target,const char* name,const auto& callback) {
            require(target->TraceConnectWithoutContext(name,callback),std::string("Missing trace: ")+name);
        };
        auto ipv4=nodes.Get(i)->GetObject<Ipv4L3Protocol>();
        connect(ipv4,"Tx",MakeBoundCallback(&ipEvent,i,"IpTx"));
        connect(ipv4,"Rx",MakeBoundCallback(&ipEvent,i,"IpRx"));
        if(i>0) {
            connect(m,"Assoc",MakeBoundCallback(&association,i,true));
            connect(m,"DeAssoc",MakeBoundCallback(&association,i,false));
        }
        connect(m,"MacTx",MakeBoundCallback(&macEvent,i,true));
        connect(m,"MacRx",MakeBoundCallback(&macEvent,i,false));
        connect(m,"AckedMpdu",MakeBoundCallback(&mpduEvent,i,true));
        connect(m,"DroppedMpdu",MakeBoundCallback(&macDrop,i));
        connect(queues[i],"Enqueue",MakeBoundCallback(&mpduEvent,i,false));
        connect(be,"BackoffTrace",MakeBoundCallback(&draw,i,true));
        connect(be,"CwTrace",MakeBoundCallback(&draw,i,false));
        connect(ph,"PhyTxPsduBegin",MakeBoundCallback(&phyTx,i));
        connect(ph->GetState(),"State",MakeBoundCallback(&phyState,i));
        connect(ph,"PhyTxEnd",MakeBoundCallback(&phyEnd,i,true));
        connect(ph,"PhyRxBegin",MakeBoundCallback(&phyBegin,i));
        connect(ph,"PhyRxEnd",MakeBoundCallback(&phyEnd,i,false));
        connect(ph,"PhyRxDrop",MakeBoundCallback(&phyDrop,i));
        connect(ph,"PhyTxDrop",MakeBoundCallback(&txDrop,i));
        connect(ph,"MonitorSnifferTx",MakeBoundCallback(&Capture::send,i));
        connect(ph,"MonitorSnifferRx",MakeBoundCallback(&Capture::receive,i));
    }
    for (int i=0;i<=PEERS;++i) {
        auto& peer=servers[i];peer.node=i;peer.channel=i;
        auto s=listeners[i]=Socket::CreateSocket(nodes.Get(i),TcpSocketFactory::GetTypeId());
        auto ip=i?addresses.GetAddress(i):Ipv4Address::GetLoopback();
        require(!s->Bind(InetSocketAddress(ip,SERVER+i)) && !s->Listen(),"TCP listen failed");
        s->SetAcceptCallback(MakeCallback(&allow),MakeBoundCallback(&accepted,&peer));
        auto& client=clients[i];client.channel=i;
        auto c=client.socket=Socket::CreateSocket(nodes.Get(0),TcpSocketFactory::GetTypeId());
        require(!c->Bind(InetSocketAddress(i?addresses.GetAddress(0):ip,CLIENT+i)),"TCP bind failed");
        c->SetConnectCallback(MakeBoundCallback(&connected,&client),MakeCallback(&closed));
        Simulator::Schedule(Seconds(1),[c,ip,i](){
            require(!c->Connect(InetSocketAddress(ip,SERVER+i)),"TCP connect failed");
        });
    }
    noiseSink=Socket::CreateSocket(nodes.Get(0),UdpSocketFactory::GetTypeId());
    noiseSource=Socket::CreateSocket(nodes.Get(4),UdpSocketFactory::GetTypeId());
    require(!noiseSink->Bind(InetSocketAddress(addresses.GetAddress(0),23000)) &&
            !noiseSource->Connect(InetSocketAddress(addresses.GetAddress(0),23000)),"Cross-traffic sockets");
    noiseSink->SetRecvCallback(MakeCallback(&receiveNoise));
    if(loadMbps) Simulator::Schedule(NanoSeconds(OFFSET+START),noise);
    if(lossDb) Simulator::Schedule(NanoSeconds(OFFSET+START),&pathLoss,lossDb);
    if(outage) Simulator::Schedule(NanoSeconds(OFFSET+28*SEC),&pathLoss,0.);
    Simulator::Stop(NanoSeconds(OFFSET));Simulator::Run();
    for (int i=0;i<=PEERS;++i) require(clients[i].connected && servers[i].connected,"TCP preflight failed");
    for (int i=1;i<N;++i) require(associated[i],"Association failed");
}


void report(bool clean) {
    std::ofstream out(path+"/summary.json");
    out<<std::setprecision(12)
       <<"{\"mode\":\""<<mode<<"\",\"seed\":"<<seed<<",\"session\":"<<session
       <<",\"clean\":"<<(clean?"true":"false")<<",\"frames_in\":"<<framesIn
       <<",\"frames_out\":"<<framesOut<<",\"bytes_in\":"<<bytesIn<<",\"bytes_out\":"<<bytesOut
       <<",\"offset_ns\":"<<OFFSET<<",\"final_ns\":"<<now()<<",\"drain_ns\":"<<drainAt
       <<",\"mcs\":"<<mcs<<",\"power_dbm\":"<<POWER<<",\"load_mbps\":"<<loadMbps
       <<",\"loss_db\":"<<lossDb<<",\"udp_sent\":"<<udpSent<<",\"udp_received\":"<<udpReceived
       <<",\"udp_bytes\":"<<1200*udpReceived<<",\"stats\":[";
    for(int i=0;i<N;++i) {
        auto& s=stats[i];
        if(i) out<<',';
        out<<"{\"node\":"<<i<<",\"mac\":\""<<macs[i]<<"\",\"tx_ppdu\":"<<s.tx_ppdu
           <<",\"tx_air_ns\":"<<s.tx_air_ns<<",\"data_mpdu\":"<<s.data_mpdu
           <<",\"retries\":"<<s.retries<<",\"acked\":"<<s.acked<<",\"mac_drop\":"<<s.mac_drop
           <<",\"retry_limit\":"<<dropRetry[i]<<",\"expired\":"<<dropExpired[i]
           <<",\"phy_rx_drop\":"<<s.phy_rx_drop<<",\"phy_tx_drop\":"<<s.phy_tx_drop
           <<",\"cw_draws\":"<<s.cw_draws<<",\"max_queue\":"<<s.max_queue
           <<",\"mac_enqueued\":"<<s.mac_enqueued<<",\"mac_tx\":"<<s.mac_tx
           <<",\"mac_rx\":"<<s.mac_rx<<",\"tcp_retx\":"<<s.tcp_retx
           <<",\"rx_signal_n\":"<<s.rx_signal_n<<",\"rx_signal_sum_dbm\":"<<s.rx_signal_sum_dbm
           <<",\"rx_noise_sum_dbm\":"<<s.rx_noise_sum_dbm<<"}";
    }
    out<<"]}\n";
    out.close();require(bool(out),"Cannot save ns3 summary");
}

void configure(std::string setting) {
    mode=setting;
    if(setting.rfind("replay:",0)==0){replaying=true;setting=setting.substr(7);}
    if(setting=="poor") loadMbps=120;
    else if(setting=="weak") lossDb=16;
    else if(setting=="off"){lossDb=160;outage=true;traceLast=35*SEC;}
    else if(setting.rfind("load:",0)==0) loadMbps=std::stod(setting.substr(5));
    else if(setting.rfind("attenuation:",0)==0) lossDb=std::stod(setting.substr(12));
    else if(setting.rfind("mcs:",0)==0) mcs=std::stoi(setting.substr(4));
    else require(setting=="good","Invalid Wi-Fi profile");
    require(loadMbps>=0 && loadMbps<=1000 && lossDb>=0 && lossDb<=200 && mcs>=0 && mcs<=9,
            "Invalid calibration parameter");
}

void serve() {
    trace.open(path+"/trace.csv");ledger.open(path+"/txrx.csv");
    replay.open(path+"/replay.bin",std::ios::binary);
    ticks.open(path+"/ticks.csv");
    require(trace && ledger && replay && ticks,"Cannot open Wi-Fi evidence");
    trace<<std::setprecision(10)<<"ns,g_ns,event,node,uid,ip_id,ip_src,ip_dst,sport,dport,tcp_seq,tcp_ack,tcp_bytes,mac_src,mac_dst,mac_seq,frag,retry,tid,ppdu,psdu_bytes,n_mpdus,duration_ns,mode,width_mhz,gi_ns,nss,power_dbm,noise_dbm,detail\n";
    ledger<<"id,flow,src,dst,channel,seq,bytes,capture_ns,write_ns,rx_ns,tcp_seq,crc32\n";
    ticks<<std::setprecision(14)<<"end_ns,node,tx_ppdu,tx_air_ns,data_mpdu,retries,acked,mac_drop,phy_rx_drop,phy_tx_drop,cw_draws,max_queue,mac_enqueued,mac_tx,mac_rx,tcp_retx,rx_signal_n,rx_signal_sum_dbm,rx_noise_sum_dbm,udp_sent,udp_received\n";
    setup();
    require(now()==0,"Startup offset mismatch");
    header(0,0);std::cout.flush();
    bool firstBatch=true;
    for (;;) {
        uint8_t prefix[12], xyz[72];
        input(prefix,12);
        uint64_t raw=net(prefix,8);
        int64_t target=raw&INT64_MAX;
        auto n=net(prefix+8,4);
        if(n==UINT32_MAX){
            require(target==now(),"Stop timestamp mismatch");
            break;
        }
        require(target>=now() && (target-now()<=SEC || (firstBatch && replaying)) && n<=200000,
                "Invalid horizon or batch");
        firstBatch=false;
        if ((raw>>63) && !draining) {
            flushTicks(now());drainAt=now();draining=true;
        }
        bool save=target>=TRACE_FIRST && target<=REPLAY_LAST;
        input(xyz,72);
        if(save){writeBytes(replay,prefix,12);writeBytes(replay,xyz,72);}
        for(int i=1;i<=PEERS;++i) {
            Vector v;
            double* fields[]={&v.x,&v.y,&v.z};
            for(int k=0;k<3;++k) {
                uint64_t bits=net(xyz+24*(i-1)+8*k,8);
                std::memcpy(fields[k],&bits,8);
                require(std::isfinite(*fields[k]),"Invalid radio position");
            }
            positions[i]->SetPosition(v);
        }
        int64_t last=now();
        while(n--) {
            input(prefix,12);
            int64_t capture=net(prefix,8);
            auto size=net(prefix+8,4);
            require(size>HEADER && size<=MAX_FRAME && capture>=last && capture<=target,
                    "Invalid frame timestamp or extent");
            auto packet=std::make_shared<Bytes>(size);
            input(packet->data(),size);
            if(save){writeBytes(replay,prefix,12);writeBytes(replay,packet->data(),size);}
            if(capture==now()) enqueue(packet);
            else Simulator::Schedule(NanoSeconds(capture-now()),&enqueue,packet);
            last=capture;
        }
        if(target>now()) {
            Simulator::Stop(NanoSeconds(target-now()));Simulator::Run();
        }
        require(now()==target,"Horizon mismatch");
        if (!draining) flushTicks(target);
        header(target,replies.size());
        for(auto& r:replies) {
            header(r.time,r.body.size());writeBytes(std::cout,r.body.data(),r.body.size());
        }
        std::cout.flush();require(bool(std::cout),"Broken controller channel");
        replies.clear();
    }
    ending=true;
    for (auto& f:pcap) f->Close();
    trace.close();ledger.close();ticks.close();replay.close();
    require(trace && ledger && ticks && replay,"Failed writing ns3 evidence");
    report(pending.empty());
    Simulator::Destroy();
}
} // namespace

int main(int argc,char** argv) {
    std::signal(SIGINT,SIG_IGN);
    std::ios::sync_with_stdio(false);std::cin.tie(nullptr);
    try {
        require(argc==5,"Usage: wifi-link mode seed session new_output_directory");
        configure(argv[1]); seed=std::stoul(argv[2]); session=std::stoul(argv[3]);path=argv[4];
        require(seed && session && !std::ifstream(path+"/txrx.csv"),"Expected unique session/output");
        serve();
        return 0;
    } catch(const std::exception& e) {
        std::cerr<<"Wi-Fi worker failed: "<<e.what()<<'\n';
        if(!path.empty() && ledger.is_open()) report(false);
        return 1;
    }
}
