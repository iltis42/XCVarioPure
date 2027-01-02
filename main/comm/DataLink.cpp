/***********************************************************
 ***   THIS DOCUMENT CONTAINS PROPRIETARY INFORMATION.   ***
 ***    IT IS THE EXCLUSIVE CONFIDENTIAL PROPERTY OF     ***
 ***     Rohs Engineering Design AND ITS AFFILIATES.     ***
 ***                                                     ***
 ***       Copyright (C) Rohs Engineering Design         ***
 ***********************************************************/

#include "DataLink.h"

#include "Messages.h"
#include "protocol/nmea/CANMasterRegMsg.h"
#include "protocol/nmea/CANClientQueryMsg.h"
#include "protocol/nmea/JumboCmdMsg.h"
#include "protocol/nmea/FlarmMsg.h"
#include "protocol/nmea/FlarmHostMsg.h"
#include "protocol/nmea/GarminMsg.h"
#include "protocol/nmea/GpsMsg.h"
#include "protocol/nmea/XCVarioMsg.h"
#include "protocol/nmea/OpenVarioMsg.h"
#include "protocol/nmea/BorgeltMsg.h"
#include "protocol/nmea/CambridgeMsg.h"
#include "protocol/nmea/SeeYouMsg.h"
#include "protocol/nmea/MagSensMsg.h"
#include "protocol/nmea/XCVSyncMsg.h"
#include "protocol/Anemoi.h"
#include "protocol/FlarmBin.h"
#include "protocol/KRT2Remote.h"
#include "protocol/MagSensBin.h"
#include "protocol/TestQuery.h"
#include "DeviceMgr.h"
#include "setup/specific/DataMonitor.h"
#include "driver/time/AliveMonitor.h"
#include "setup/SetupNG.h"
#include "logdefnone.h"

#include <array>
#include <cstring>

class GpsBn80Plugin final : public NmeaPlugin
{
public:
    explicit GpsBn80Plugin(NmeaPrtcl &nr) : NmeaPlugin(nr, GPS_BN80_P, false) {}
    const ParserEntry* getPT() const override {
        static const ParserEntry end[] = {{Key{}, ParserInfo{}}};
        return end;
    }
};

DataLink::DataLink(int listen_port, int itfid) :
    _itf_id(ItfTarget((InterfaceId)itfid,listen_port))
{
    _route_mutex = xSemaphoreCreateMutex();
}

DataLink::~DataLink()
{
    if (_gps_bn80_query_timer) {
        xTimerStop(_gps_bn80_query_timer, 0);
        xTimerDelete(_gps_bn80_query_timer, 0);
        _gps_bn80_query_timer = nullptr;
    }
    for (ProtocolItf* it : std::array<ProtocolItf*, 2>{_nmea, _binary}) {
        if ( it ) {
            delete it;
        }
    }
}

void DataLink::enforceNmea(DeviceId did, int sendport, ProtocolType ptyp)
{
    if ( !_nmea ) {
        // Create an NMEA protocol first
        _nmea = new NmeaPrtcl(did, sendport, ptyp, _sm, *this);
    }
}

// protocol factory
// returns the list of protocols that were added
EnumList DataLink::addProtocol(ProtocolType ptyp, DeviceId did, int sendport)
{
    if (did == GPS_BN80_DEV || ptyp == GPS_BN80_P || _did == GPS_BN80_DEV) {
        esp_log_write(ESP_LOG_INFO, "GPS_BN80_LIFE",
                      "addProtocol ENTER: this=%p did=%d ptyp=%d sendport=%d link_did=%d nmea=%p binary=%p active=%p",
                      static_cast<void*>(this), static_cast<int>(did), static_cast<int>(ptyp), sendport,
                      static_cast<int>(_did), static_cast<void*>(_nmea), static_cast<void*>(_binary),
                      static_cast<void*>(_active));
    }
    ProtocolItf *tmp = nullptr;
    EnumList ret;

    // Check if already there
    if ( _nmea && _nmea->hasProtocol(ptyp) ) {
        tmp = _nmea;
    } else if (_binary && _binary->hasProtocol(ptyp)) {
        tmp = _binary;
    }
    if ( tmp ) {
        ESP_LOGW(FNAME, "Double insertion of device/protocol %d/%d.", did, ptyp);
        return ret;
    }

    // Check device id is equal to all others
    if ( _did != NO_DEVICE ) {
        if ( (_nmea && _nmea->getDeviceId() != did)
            || (_binary && _binary->getDeviceId() != did) )
        {
            ESP_LOGW(FNAME, "dLink itf/port %d/%d %d shared with %d.", _itf_id.iid, _itf_id.port, _did, did);
        }
    }
    
    // Set first to mark the most recent activity,
    // this influences the nmea plugin creation
    _did = did; // set the device id for routing
    ESP_LOGI(FNAME, "DL set dev id %d", _did);

    // Create a new one
    ret.insert(ptyp);
    switch (ptyp)
    {
    case ANEMOI_P:
        ESP_LOGI(FNAME, "New AnemoiBinary");
        tmp = new Anemoi(sendport, _sm, *this);
        break;
    case REGISTRATION_P:
        ESP_LOGI(FNAME, "New CANMasterReg");
        enforceNmea(did, sendport, ptyp);
        _nmea->addPlugin(new CANMasterRegMsg(*_nmea));
        if ( xcv_role.get() == SECOND_ROLE ) {
            _nmea->addPlugin(new CANClientQueryMsg(*_nmea));
            ret.insert(XCVQUERY_P);
        }
        tmp = _nmea;
        break;
    case JUMBOCMD_P:
        ESP_LOGI(FNAME, "New JumboCmd");
        enforceNmea(did, sendport, ptyp);
        _nmea->addPlugin(new JumboCmdMsg(*_nmea));
        tmp = _nmea;
        break;
    case FLARM_P:
        ESP_LOGI(FNAME, "New Flarm");
        enforceNmea(did, sendport, ptyp);
        _nmea->addAliveMonitor(new AliveMonitor(&flarm_alive));
        _nmea->addPlugin(new GpsMsg(*_nmea));
        ret.insert(NMEASTD_P);
        _nmea->addPlugin(new GarminMsg(*_nmea));
        ret.insert(GARMIN_P);
        _nmea->addPlugin(new FlarmMsg(*_nmea));
        tmp = _nmea;
        break;
    case FLARMHOST_P:
        ESP_LOGI(FNAME, "New FlarmHost");
         enforceNmea(did, sendport, ptyp);
        _nmea->addPlugin(new FlarmHostMsg(*_nmea));
        tmp = _nmea;
        break;
    case FLARMBIN_P:
        ESP_LOGI(FNAME, "New FlarmBinary");
        tmp = new FlarmBinary(did, sendport, _sm, *this);
        break;
    case MAGSENS_P:
        ESP_LOGI(FNAME, "New CAN MagSens");
        enforceNmea(did, sendport, ptyp);
        _nmea->addPlugin(new MagSensMsg(*_nmea));
        tmp = _nmea;
        break;
    case MAGSENSBIN_P:
        ESP_LOGI(FNAME, "New MAGCANBinary");
        tmp = new MagSensBin(sendport, _sm, *this);
        tmp->addAliveMonitor(new AliveMonitor(&mags_alive, 200));
        break;
    case XCVARIO_P:
    {
        ESP_LOGI(FNAME, "New XCVario");
        enforceNmea(did, sendport, ptyp);
        _nmea->addPlugin(new XCVarioMsg(*_nmea));
        _nmea->addPlugin(new CambridgeMsg(*_nmea, true));
        ret.insert(CAMBRIDGE_P);
        ToyNmeaPrtcl = _nmea;
        tmp = _nmea;
        break;
    }
    case XCVSYNC_P:
        ESP_LOGI(FNAME, "New XCVsync");
        enforceNmea(did, sendport, ptyp);
        _nmea->addAliveMonitor(new AliveMonitor(&xcv_alive, 800));
        _nmea->addPlugin(new XCVSyncMsg(*_nmea, did==XCVARIOSECOND_DEV, _itf_id == CAN_BUS));
        tmp = _nmea;
        break;
    case OPENVARIO_P:
    {
        ESP_LOGI(FNAME, "New OpenVario");
        enforceNmea(did, sendport, ptyp);
        _nmea->addPlugin(new OpenVarioMsg(*_nmea));
        _nmea->addPlugin(new CambridgeMsg(*_nmea, true));
        ret.insert(CAMBRIDGE_P);
        ToyNmeaPrtcl = _nmea;
        tmp = _nmea;
        break;
    }
    case BORGELT_P:
    {
        ESP_LOGI(FNAME, "New Borgelt");
        enforceNmea(did, sendport, ptyp);
        _nmea->addPlugin(new BorgeltMsg(*_nmea));
        _nmea->addPlugin(new CambridgeMsg(*_nmea, true));
        ret.insert(CAMBRIDGE_P);
        ToyNmeaPrtcl = _nmea;
        tmp = _nmea;
        break;
    }
    case CAMBRIDGE_P:
    {
        ESP_LOGI(FNAME, "New Cambridge");
        enforceNmea(did, sendport, ptyp);
        _nmea->addPlugin(new CambridgeMsg(*_nmea, false));
        ToyNmeaPrtcl = _nmea;
        tmp = _nmea;
        break;
    }
    case KRT2_REMOTE_P:
        ESP_LOGI(FNAME, "New KRT2 Remote");
        tmp = new KRT2Remote(sendport, _sm, *this);
        break;
    case SEEYOU_P:
    {
        ESP_LOGI(FNAME, "New SeeYou");
        enforceNmea(did, sendport, ptyp);
        _nmea->addPlugin(new SeeYouMsg(*_nmea));
        ToyNmeaPrtcl = _nmea;
        tmp = _nmea;
        break;
    }
    case GPS_BN80_P:
        ESP_LOGI(FNAME, "New GPS BN 80 (NMEA stream + parallel UBX monitor)");
        enforceNmea(did, sendport, ptyp);
        _nmea->addPlugin(new GpsBn80Plugin(*_nmea));
        tmp = _nmea;
        break;
    case TEST_P:
        ESP_LOGI(FNAME, "New Test Proto");
        // tmp = new TestQuery(did, sendport, _sm, *this); todo, test proto does not fit into scheme any more
        break;
    default:
        ret.clear();
        break;
    }
    ESP_LOGI(FNAME, "On send port %d", sendport);

    if ( tmp ) {

        if ( tmp->isBinary() ) {
            _binary = tmp;
            if ( !_nmea ) { _active = tmp; }
        } else {
            _active = tmp;
        }
    }

    if (did == GPS_BN80_DEV || ptyp == GPS_BN80_P || _did == GPS_BN80_DEV) {
        esp_log_write(ESP_LOG_INFO, "GPS_BN80_LIFE",
                      "addProtocol EXIT: this=%p did=%d ptyp=%d link_did=%d added=%d has_bn80=%d nmea=%p binary=%p active=%p",
                      static_cast<void*>(this), static_cast<int>(did), static_cast<int>(ptyp),
                      static_cast<int>(_did), static_cast<int>(ret.size()),
                      static_cast<int>(hasProtocol(GPS_BN80_P)), static_cast<void*>(_nmea),
                      static_cast<void*>(_binary), static_cast<void*>(_active));
    }
    return ret;
}

ProtocolItf* DataLink::getProtocol(ProtocolType ptyp) const
{
    // ESP_LOGI(FNAME, "DL itf%d port%d did%d looking for proto%d", _itf_id.iid, _itf_id.port, _did, ptyp);
    if ( ptyp == NO_ONE ) {
        if ( _nmea ) {
            return _nmea;
        }
        else {
            return _binary;
        }
    }
    else {
        if ( _nmea && _nmea->hasProtocol(ptyp) ) {
            return _nmea;
        }
        else if ( _binary && _binary->getProtocolId() == ptyp ) {
            return _binary;
        }
    }
    return nullptr;
}

bool DataLink::hasProtocol(ProtocolType ptyp) const
{
    if ( _nmea && _nmea->hasProtocol(ptyp) ) {
        return true;
    }
    else if ( _binary && _binary->getProtocolId() == ptyp ) {
        return true;
    }
    return false;
}

void DataLink::removeProtocol(ProtocolType ptyp)
{
    if (_did == GPS_BN80_DEV || ptyp == GPS_BN80_P) {
        esp_log_write(ESP_LOG_INFO, "GPS_BN80_LIFE",
                      "removeProtocol ENTER: this=%p link_did=%d ptyp=%d has_bn80=%d nmea=%p binary=%p active=%p",
                      static_cast<void*>(this), static_cast<int>(_did), static_cast<int>(ptyp),
                      static_cast<int>(hasProtocol(GPS_BN80_P)), static_cast<void*>(_nmea),
                      static_cast<void*>(_binary), static_cast<void*>(_active));
    }
    if ( _nmea && _nmea->hasProtocol(ptyp) ) {
        ESP_LOGI(FNAME, "Remove protocol %d", ptyp);
        _nmea->removeProtocol(ptyp);
        if ( _nmea->getNrPlugs() == 0 ) {
            delete(_nmea);
            _nmea = nullptr;
            _active = _binary;
        }
    }
    else if ( _binary && _binary->getProtocolId() == ptyp ) {
        delete(_binary);
        _binary = nullptr;
        _active = _nmea;
    }
    if (_did == GPS_BN80_DEV || ptyp == GPS_BN80_P) {
        esp_log_write(ESP_LOG_INFO, "GPS_BN80_LIFE",
                      "removeProtocol EXIT: this=%p link_did=%d ptyp=%d has_bn80=%d nmea=%p binary=%p active=%p",
                      static_cast<void*>(this), static_cast<int>(_did), static_cast<int>(ptyp),
                      static_cast<int>(hasProtocol(GPS_BN80_P)), static_cast<void*>(_nmea),
                      static_cast<void*>(_binary), static_cast<void*>(_active));
    }
}

void DataLink::process(const char *packet, int len)
{
    // Feed the data monitor
    if (_monitoring) {
        DM->monitorString(DIR_RX, _active && _active->isBinary(), packet, len);
    }

    // Focused BN-80 routing diagnostic; keep this before all early returns.
    const bool bn80_protocol = hasProtocol(GPS_BN80_P);
    esp_log_write(ESP_LOG_INFO, "GPS_BN80", "RX entry: did=%d active=%p active_did=%d active_binary=%d "
             "bn80_protocol=%d packet=%p len=%d",
             static_cast<int>(_did),
             static_cast<void*>(_active),
             _active ? static_cast<int>(_active->getDeviceId()) : -1,
             _active ? static_cast<int>(_active->isBinary()) : 0,
             static_cast<int>(bn80_protocol),
             static_cast<const void*>(packet),
             len);

    if (_active == nullptr) {
        return;
    }

    if (packet == nullptr)
    {
        // Special use, "no data" timeout, might be expected and normal
        // plenty of use case options, none right now
        return;
    }

    // Arm the version query when the first bytes arrive after the BN-80 is connected.
    if (_did == GPS_BN80_DEV && hasProtocol(GPS_BN80_P) && !_gps_bn80_query_started) {
        ProtocolItf *bn80 = getProtocol(GPS_BN80_P);
        if (bn80) startGpsBn80VersionQuery(bn80->getSendPort());
    }

    // Inspect the raw stream in parallel; the NMEA parser still receives every byte.
    feedGpsBn80Ubx(reinterpret_cast<const uint8_t*>(packet), len);

    // if ( _active->isBinary() ) {
    //     ESP_LOGI(FNAME, "dev %d", _active->getDeviceId());
    //     ESP_LOG_BUFFER_HEXDUMP("GPS_BN80", packet, len, ESP_LOG_INFO);
    // } else {
    //     std::string str(packet, len);
    //     ESP_LOGI(FNAME, "%d> %s", _active->getDeviceId(), str.c_str());
    // }
    
    ESP_LOGD(FNAME, "%d proc %dchar: %c", _itf_id.iid, len, *packet);
    // process every frame byte through state machine
    for (; len > 0; ) {
        dl_control_t control = dl_control_t(NOACTION);
        if ( _sm.checkSpaceOne() ) // only check for one byte buffer space, beyond that it is protocol resposibility
        {
            control = _active->nextBytes(packet, len);
            if ( control.act & FORWARD_BIT ) {
                // DeviceId did = (control.did) ? control.did : _active->getDeviceId();
                ESP_LOGI(FNAME, "forward %d", control.did);
                doForward(control.did);
            }
            if ( control.act == NXT_PROTO ) {
                switchProtocol();
                break; // end loop immediately
            }
        } else {
            _sm.reset();
        }
        len -= control.pcount;
        packet += control.pcount;
    }
}


void DataLink::startGpsBn80VersionQuery(int sendport)
{
    if (_gps_bn80_query_started) return;
    if (!_gps_bn80_query_timer) {
        _gps_bn80_query_timer = xTimerCreate("bn80ver", pdMS_TO_TICKS(500), pdFALSE,
                                             this, &DataLink::gpsBn80VersionTimerCallback);
    }
    if (!_gps_bn80_query_timer) {
        esp_log_write(ESP_LOG_ERROR, "GPS_BN80", "Could not create MON-VER query timer");
        return;
    }
    _gps_bn80_query_started = true;
    _gps_bn80_sendport = sendport;
    _gps_bn80_query_attempts = 0;
    _gps_bn80_query_received = false;
    esp_log_write(ESP_LOG_INFO, "GPS_BN80", "First RX detected; scheduling MON-VER query in 500 ms (port=%d)",
                   sendport);
    if (xTimerStart(_gps_bn80_query_timer, 0) != pdPASS) {
        esp_log_write(ESP_LOG_WARN, "GPS_BN80", "Could not start MON-VER query timer");
        _gps_bn80_query_started = false;
    }
}

void DataLink::gpsBn80VersionTimerCallback(TimerHandle_t timer)
{
    auto *self = static_cast<DataLink*>(pvTimerGetTimerID(timer));
    if (!self || self->_gps_bn80_query_received) return;

    self->sendGpsBn80VersionQuery();
    if (!self->_gps_bn80_query_received && self->_gps_bn80_query_attempts < 3) {
        xTimerChangePeriod(timer, pdMS_TO_TICKS(2000), 0);
    }
}

void DataLink::sendGpsBn80VersionQuery()
{
    if (_gps_bn80_query_received || _gps_bn80_query_attempts >= 3) return;
    static constexpr char request[] = {char(0xB5), char(0x62), char(0x0A), char(0x04),
                                       char(0x00), char(0x00), char(0x0E), char(0x34)};
    ++_gps_bn80_query_attempts;
    Message *msg = DEV::acqMessage(GPS_BN80_DEV, _gps_bn80_sendport);
    if (!msg) {
        esp_log_write(ESP_LOG_WARN, "GPS_BN80", "No message buffer for MON-VER request (attempt %u)",
                      static_cast<unsigned>(_gps_bn80_query_attempts));
        return;
    }
    msg->buffer.assign(request, sizeof(request));
    esp_log_write(ESP_LOG_INFO, "GPS_BN80_TX", "Queue MON-VER request attempt %u/3: port=%d",
                  static_cast<unsigned>(_gps_bn80_query_attempts), _gps_bn80_sendport);
    ESP_LOG_BUFFER_HEXDUMP("GPS_BN80_TX", request, sizeof(request), ESP_LOG_INFO);
    if (!DEV::Send(msg)) {
        esp_log_write(ESP_LOG_WARN, "GPS_BN80_TX", "Could not queue MON-VER request");
    }
}

void DataLink::resetGpsBn80Ubx()
{
    _ubx_state = UbxState::Sync1;
    _ubx_len = _ubx_pos = 0;
    _ubx_ck_a = _ubx_ck_b = 0;
}

void DataLink::feedGpsBn80Ubx(const uint8_t *data, int len)
{
    auto checksum = [this](uint8_t b) {
        _ubx_ck_a = uint8_t(_ubx_ck_a + b);
        _ubx_ck_b = uint8_t(_ubx_ck_b + _ubx_ck_a);
    };
    for (int i = 0; i < len; ++i) {
        const uint8_t b = data[i];
        switch (_ubx_state) {
        case UbxState::Sync1:
            if (b == 0xB5) _ubx_state = UbxState::Sync2;
            break;
        case UbxState::Sync2:
            if (b == 0x62) {
                _ubx_ck_a = _ubx_ck_b = 0;
                _ubx_state = UbxState::Class;
            } else {
                _ubx_state = (b == 0xB5) ? UbxState::Sync2 : UbxState::Sync1;
            }
            break;
        case UbxState::Class:
            _ubx_class = b; checksum(b); _ubx_state = UbxState::Id; break;
        case UbxState::Id:
            _ubx_id = b; checksum(b); _ubx_state = UbxState::Len1; break;
        case UbxState::Len1:
            _ubx_len = b; checksum(b); _ubx_state = UbxState::Len2; break;
        case UbxState::Len2:
            _ubx_len |= uint16_t(b) << 8; checksum(b); _ubx_pos = 0;
            if (_ubx_len > 4096) resetGpsBn80Ubx();
            else _ubx_state = (_ubx_len == 0) ? UbxState::CkA : UbxState::Payload;
            break;
        case UbxState::Payload:
            if (_ubx_class == 0x0A && _ubx_id == 0x04 && _ubx_pos < sizeof(_ubx_version))
                _ubx_version[_ubx_pos] = char(b);
            checksum(b);
            if (++_ubx_pos >= _ubx_len) _ubx_state = UbxState::CkA;
            break;
        case UbxState::CkA:
            if (b == _ubx_ck_a) _ubx_state = UbxState::CkB;
            else resetGpsBn80Ubx();
            break;
        case UbxState::CkB:
            if (b == _ubx_ck_b && _ubx_class == 0x0A && _ubx_id == 0x04 &&
                _ubx_len >= 40 && ((_ubx_len - 40) % 30) == 0) {
                char sw[31] = {}, hw[11] = {};
                memcpy(sw, _ubx_version, 30);
                memcpy(hw, _ubx_version + 30, 10);
                _gps_bn80_query_received = true;
                if (_gps_bn80_query_timer) xTimerStop(_gps_bn80_query_timer, 0);
                ESP_LOGI(FNAME, "GPS BN 80 firmware: SW=%s HW=%s", sw, hw);
            }
            resetGpsBn80Ubx();
            break;
        }
    }
}

ProtocolItf* DataLink::goBIN()
{
    if ( _binary && _active != _binary ) {
        _active = _binary;
        ESP_LOGI(FNAME, "Switch to binary protocol %d(%d)", _active->getProtocolId(),_active->isBinary());
        _sm.reset();
    }
    return _binary;
}

void DataLink::goNMEA()
{
    if ( _nmea && _active != _nmea ) {
        _active = _nmea;
        ESP_LOGI(FNAME, "Switch to nmea protocol %d(%d)", _active->getProtocolId(),_active->isBinary());
        _sm.reset();
    }
}

void DataLink::switchProtocol()
{
    if ( _active == _nmea ) {
        goBIN();
    }
    else {
        goNMEA();
    }
}

NmeaPlugin *DataLink::getNmeaPlugin(ProtocolType pid) const
{
    if ( _nmea ) {
        return _nmea->getPlugin(_active->getProtocolId());
    }
    return nullptr;
}

// called from different contexts
void DataLink::updateRoutes(DeviceId did)
{
    ESP_LOGI(FNAME, "get routing for d%d/i%d/o%d", did, _itf_id.getItfId(), _itf_id.port);
    xSemaphoreTake(_route_mutex, portMAX_DELAY);
    _routes = DEVMAN->getRouting(RoutingTarget(did, ItfTarget(_itf_id.iid, _itf_id.port)));
    xSemaphoreGive(_route_mutex);
}

PortList DataLink::getAllSendPorts() const
{
    PortList pl;
    for (ProtocolItf* it : std::array<ProtocolItf*, 2>{_nmea, _binary}) {
        if ( it ) {
            pl.insert(it->getSendPort());
        }
    }
    return pl;
}

void DataLink::dumpProto()
{
    ESP_LOGI(FNAME, "    listen port %d", getPort());
    if ( _nmea ) {
        ESP_LOGI(FNAME, "       nm did%d\tpid%d\tsp%d%c", _nmea->getDeviceId(), _nmea->getProtocolId(), _nmea->getSendPort(), (_nmea==_active)?'<':' ');
        for ([[maybe_unused]] auto it : _nmea->getAllPlugs() ) {
            ESP_LOGI(FNAME, "       nm plugin %d%c", it->getPtyp(), it->getAuto()?'a':'x');
        }
    }
    if ( _binary ) {
            ESP_LOGI(FNAME, "       bi did%d\tpid%d\tsp%d%c", _binary->getDeviceId(), _binary->getProtocolId(), _binary->getSendPort(), (_binary==_active)?'<':' ');
    }
}

bool DataLink::isBinActive() const
{
    return _active->isBinary();
}

// called only from one and always same itf receiver context
void DataLink::doForward(DeviceId src_dev)
{
    // consider forwarding
    // std::string log("route ");
    // log += std::to_string(src_dev) + "/" + std::to_string(_itf_id.port) + " to ";
    xSemaphoreTake(_route_mutex, portMAX_DELAY);
    for ( const RoutingTarget target : _routes ) {
        Message* msg = DEV::plsMessage(target);
        if ( msg ) {
            // log += std::to_string(target.did) + "/" + std::to_string(target.getItfTarget().port) + ", ";
            msg->buffer = _sm._frame;
            DEV::Send(msg);
        }
    }
    xSemaphoreGive(_route_mutex);
    // if ( _routes.size() > 0 ) {
    //     ESP_LOGI(FNAME, "%s", log.c_str());
    // }
}
