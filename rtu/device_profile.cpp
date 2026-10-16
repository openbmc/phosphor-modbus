#include "device_profile.hpp"

#include <nlohmann/json.hpp>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>

namespace phosphor::modbus::rtu::profile
{

using json = nlohmann::json;

static constexpr auto profileDir = PROFILE_DIR;
static constexpr auto defaultPrecision = static_cast<uint8_t>(0);
static constexpr auto defaultScale = 1.0;
static constexpr auto defaultShift = 0.0;
static constexpr auto defaultIsSigned = false;

static auto parseHexOffset(const json& j, const std::string& field) -> uint16_t
{
    auto str = j.at(field).get<std::string>();
    return static_cast<uint16_t>(std::stoul(str, nullptr, 16));
}

static const std::unordered_map<std::string, Parity> parityMap = {
    {"None", Parity::none},
    {"Even", Parity::even},
    {"Odd", Parity::odd},
};

static const std::unordered_map<std::string, InventoryDataType>
    inventoryDataTypeMap = {
        {"BuildDate", InventoryDataType::buildDate},
        {"Manufacturer", InventoryDataType::manufacturer},
        {"Model", InventoryDataType::model},
        {"PartNumber", InventoryDataType::partNumber},
        {"SerialNumber", InventoryDataType::serialNumber},
        {"SparePartNumber", InventoryDataType::sparePartNumber},
};

static const std::unordered_map<std::string, SensorType> sensorTypeMap = {
    {"FanTach", SensorType::fanTach},
    {"LiquidFlow", SensorType::liquidFlow},
    {"Power", SensorType::power},
    {"Pressure", SensorType::pressure},
    {"Temperature", SensorType::temperature},
    {"Voltage", SensorType::voltage},
    {"Current", SensorType::current},
    {"Airflow", SensorType::airflow},
    {"Altitude", SensorType::altitude},
    {"Energy", SensorType::energy},
    {"Frequency", SensorType::frequency},
    {"Humidity", SensorType::humidity},
    {"Utilization", SensorType::utilization},
    {"Valve", SensorType::valve},
    {"Charge", SensorType::charge},
    {"RotationalPosition", SensorType::rotationalPosition},
};

static const std::unordered_map<std::string, SensorFormat> sensorFormatMap = {
    {"FixedPoint", SensorFormat::fixedPoint},
    {"Float32", SensorFormat::float32},
    {"Integer", SensorFormat::integer},
};

static const std::unordered_map<std::string, InventoryFormat>
    inventoryFormatMap = {
        {"String", InventoryFormat::string},
        {"Integer", InventoryFormat::integer},
};

static const std::unordered_map<std::string, StatusType> statusTypeMap = {
    {"ControllerFailure", StatusType::controllerFailure},
    {"FanFailure", StatusType::fanFailure},
    {"FilterFailure", StatusType::filterFailure},
    {"PowerFault", StatusType::powerFault},
    {"PumpFailure", StatusType::pumpFailure},
    {"LeakDetectedCritical", StatusType::leakDetectedCritical},
    {"LeakDetectedWarning", StatusType::leakDetectedWarning},
    {"SensorFailure", StatusType::sensorFailure},
    {"SensorReadingCritical", StatusType::sensorReadingCritical},
    {"SensorReadingWarning", StatusType::sensorReadingWarning},
};

static const std::unordered_map<std::string, MetricType> metricTypeMap = {
    {"ValveClosedDuration", MetricType::valveClosedDuration},
    {"ValveOpenDuration", MetricType::valveOpenDuration},
};

static const std::unordered_map<std::string, FirmwareRegisterType>
    firmwareRegisterTypeMap = {
        {"Version", FirmwareRegisterType::version},
        {"Update", FirmwareRegisterType::update},
};

static const std::unordered_map<std::string, FirmwareFormat> firmwareFormatMap =
    {
        {"String", FirmwareFormat::string},
        {"Integer", FirmwareFormat::integer},
};

static const std::unordered_map<std::string, ConfigType> configTypeMap = {
    {"UnixTime", ConfigType::unixTime},
    {"Init", ConfigType::init},
};

static const std::unordered_map<std::string, BlackboxType> blackboxTypeMap = {
    {"FileRecord", BlackboxType::fileRecord},
    {"Mailbox", BlackboxType::mailbox},
};

static const std::unordered_map<std::string, DeviceType> deviceTypeMap = {
    {"BatteryBackupUnit", DeviceType::batteryBackupUnit},
    {"CapacitorBankUnit", DeviceType::capacitorBankUnit},
    {"FlowMeter", DeviceType::flowMeter},
    {"HeatExchanger", DeviceType::heatExchanger},
    {"PowerMonitorModule", DeviceType::powerMonitorModule},
    {"PowerShelf", DeviceType::powerShelf},
    {"PowerSupplyUnit", DeviceType::powerSupplyUnit},
    {"ReservoirPumpUnit", DeviceType::reservoirPumpUnit},
    {"Valve", DeviceType::valve},
};

static const std::unordered_map<std::string, DeviceModel> deviceModelMap = {
    {"Artesyn7000552480000", DeviceModel::Artesyn7000552480000},
    {"Artesyn7000552531000", DeviceModel::Artesyn7000552531000},
    {"Artesyn7000555240000", DeviceModel::Artesyn7000555240000},
    {"BelimoEV200ARXE", DeviceModel::BelimoEV200ARXE},
    {"Danfoss003Z8540", DeviceModel::Danfoss003Z8540},
    {"DeltaBBUBC100AE000", DeviceModel::DeltaBBUBC100AE000},
    {"DeltaBBUBS723AE000", DeviceModel::DeltaBBUBS723AE000},
    {"DeltaBBUBU123AE000", DeviceModel::DeltaBBUBU123AE000},
    {"DeltaECD17020037", DeviceModel::DeltaECD17020037},
    {"DeltaECD27010006", DeviceModel::DeltaECD27010006},
    {"DeltaECD68000047", DeviceModel::DeltaECD68000047},
    {"DeltaECD68000049", DeviceModel::DeltaECD68000049},
    {"DeltaECD70000017", DeviceModel::DeltaECD70000017},
    {"DeltaECD70000020", DeviceModel::DeltaECD70000020},
    {"DeltaRDF040DSS5193E0", DeviceModel::DeltaRDF040DSS5193E0},
    {"PanasonicBJA3C0002A", DeviceModel::PanasonicBJA3C0002A},
    {"PanasonicBJBPM103A", DeviceModel::PanasonicBJBPM103A},
    {"PanasonicBJBSB103A", DeviceModel::PanasonicBJBSB103A},
};

template <typename EnumType>
static auto lookupEnum(const std::unordered_map<std::string, EnumType>& map,
                       const std::string& value, const std::string& fieldName)
    -> EnumType
{
    auto it = map.find(value);
    if (it == map.end())
    {
        throw std::invalid_argument("Unknown " + fieldName + ": " + value);
    }
    return it->second;
}

static auto parseTimeout(const json& j) -> std::chrono::microseconds
{
    if (!j.contains("Timeout"))
    {
        return modbusRTUTimeout;
    }

    const auto seconds = j.at("Timeout").get<double>();
    using Rep = std::chrono::microseconds::rep;
    // Round to the nearest microsecond rather than truncating the binary
    // representation of decimal seconds (for example, 0.3).
    const auto micros = std::round(seconds * 1000000.0L);
    // The exclusive power-of-two bound remains exact even when the
    // floating-point type cannot represent Rep's maximum exactly.
    if (!std::isfinite(seconds) || seconds < 0.000001 ||
        micros >= std::ldexp(1.0L, std::numeric_limits<Rep>::digits))
    {
        throw std::invalid_argument(
            "Invalid Timeout: " + std::to_string(seconds));
    }
    return std::chrono::microseconds(static_cast<Rep>(micros));
}

static void from_json(const json& j, InventoryRegister& r)
{
    r.type = lookupEnum(inventoryDataTypeMap, j.at("Type").get<std::string>(),
                        "Type");
    r.offset = parseHexOffset(j, "Offset");
    r.size = j.at("Size").get<uint8_t>();
    if (j.contains("Format"))
    {
        r.format = lookupEnum(inventoryFormatMap,
                              j.at("Format").get<std::string>(), "Format");
    }
}

static void validateFormatSize(SensorFormat format, uint8_t size,
                               const std::string& name)
{
    if (format == SensorFormat::float32 && size != 2)
    {
        throw std::invalid_argument(
            "Float32 format requires Size 2 for " + name);
    }
}

static void from_json(const json& j, SensorRegister& r)
{
    r.name = j.at("Name").get<std::string>();
    r.type = lookupEnum(sensorTypeMap, j.at("Type").get<std::string>(), "Type");
    r.offset = parseHexOffset(j, "Offset");
    r.size = j.at("Size").get<uint8_t>();
    r.precision = j.value("Precision", defaultPrecision);
    r.scale = j.value("Scale", defaultScale);
    r.shift = j.value("Shift", defaultShift);
    r.isSigned = j.value("IsSigned", defaultIsSigned);
    r.format = lookupEnum(sensorFormatMap, j.at("Format").get<std::string>(),
                          "Format");
    validateFormatSize(r.format, r.size, r.name);
}

static void from_json(const json& j, StatusBit& b)
{
    b.name = j.at("Name").get<std::string>();
    b.type = lookupEnum(statusTypeMap, j.at("Type").get<std::string>(), "Type");
    b.bitPosition = j.at("BitPosition").get<uint8_t>();
    b.value = j.at("Value").get<bool>();
}

template <typename T, typename KeyFn>
static void validateUnique(const std::vector<T>& items,
                           const std::string& context, KeyFn getKey)
{
    std::unordered_set<std::string> keys;
    for (const auto& item : items)
    {
        auto key = getKey(item);
        if (!keys.insert(key).second)
        {
            throw std::invalid_argument("Duplicate " + context + ": " + key);
        }
    }
}

static auto parseStatusRegisters(const json& j) -> std::vector<StatusRegister>
{
    std::vector<StatusRegister> statusRegisters;
    for (const auto& reg : j)
    {
        StatusRegister statusRegister;
        statusRegister.offset = parseHexOffset(reg, "Offset");
        statusRegister.bits = reg.at("Bits").get<std::vector<StatusBit>>();
        if (reg.contains("Name") && !reg.at("Name").get<std::string>().empty())
        {
            statusRegister.name = reg.at("Name").get<std::string>();
            for (auto& bit : statusRegister.bits)
            {
                bit.name = statusRegister.name + "_" + bit.name;
            }
        }
        validateUnique(statusRegister.bits, "status bit name",
                       [](const StatusBit& b) { return b.name; });
        statusRegisters.push_back(std::move(statusRegister));
    }
    validateUnique(statusRegisters, "status register offset",
                   [](const StatusRegister& r) {
                       return std::to_string(r.offset);
                   });
    return statusRegisters;
}

static void from_json(const json& j, ProbeRegister& r)
{
    r.offset = parseHexOffset(j, "Offset");
    r.size = j.at("Size").get<uint8_t>();
    const auto& expectedValue = j.at("ExpectedValue");
    if (expectedValue.is_string())
    {
        r.expectedValue = expectedValue.get<std::string>();
    }
    else
    {
        r.expectedValue = expectedValue.get<uint64_t>();
    }
}

static void from_json(const json& j, MetricRegister& r)
{
    r.name = j.at("Name").get<std::string>();
    r.type = lookupEnum(metricTypeMap, j.at("Type").get<std::string>(), "Type");
    r.offset = parseHexOffset(j, "Offset");
    r.size = j.at("Size").get<uint8_t>();
    r.precision = j.value("Precision", defaultPrecision);
    r.scale = j.value("Scale", defaultScale);
    r.shift = j.value("Shift", defaultShift);
    r.isSigned = j.value("IsSigned", defaultIsSigned);
    r.format = lookupEnum(sensorFormatMap, j.at("Format").get<std::string>(),
                          "Format");
    validateFormatSize(r.format, r.size, r.name);
}

static void from_json(const json& j, FirmwareRegister& r)
{
    r.name = j.at("Name").get<std::string>();
    r.type = lookupEnum(firmwareRegisterTypeMap,
                        j.at("Type").get<std::string>(), "Type");
    r.offset = parseHexOffset(j, "Offset");
    r.size = j.at("Size").get<uint8_t>();
    if (j.contains("Format"))
    {
        r.format = lookupEnum(firmwareFormatMap,
                              j.at("Format").get<std::string>(), "Format");
    }
}

static void from_json(const json& j, ConfigRegister& r)
{
    if (j.contains("Name"))
    {
        r.name = j.at("Name").get<std::string>();
    }
    r.type = lookupEnum(configTypeMap, j.at("Type").get<std::string>(), "Type");
    r.offset = parseHexOffset(j, "Offset");

    if (r.type == ConfigType::init)
    {
        if (!j.contains("Name"))
        {
            throw std::invalid_argument("Init config register requires Name");
        }
        if (j.contains("Period"))
        {
            throw std::invalid_argument(
                "Init config register must not have Period: " + r.name);
        }
        if (j.contains("Default"))
        {
            // Default is an array with one 16-bit word per register; its length
            // is the register count. A Size may still be given, but it must
            // then match that length.
            r.defaultValue = j.at("Default").get<std::vector<uint16_t>>();
            r.size = static_cast<uint8_t>(r.defaultValue.size());
            if (j.contains("Size") && j.at("Size").get<uint8_t>() != r.size)
            {
                throw std::invalid_argument(
                    "Init Size must match Default length for " + r.name);
            }
        }
        else
        {
            // No value yet, so the size must be declared explicitly.
            if (!j.contains("Size"))
            {
                throw std::invalid_argument(
                    "Init config register without a Default requires Size: " +
                    r.name);
            }
            r.size = j.at("Size").get<uint8_t>();
        }
    }
    else
    {
        r.size = j.at("Size").get<uint8_t>();
        if (j.contains("Period"))
        {
            r.period = j.at("Period").get<uint32_t>();
        }
        if (j.contains("Default"))
        {
            throw std::invalid_argument(
                "Default is only valid for Init config register: " + r.name);
        }
    }
}

static void from_json(const json& j, Blackbox& b)
{
    b.type =
        lookupEnum(blackboxTypeMap, j.at("Type").get<std::string>(), "Type");
    b.sections = j.at("Sections").get<std::vector<uint16_t>>();
    b.length = j.at("Length").get<uint16_t>();

    if (b.type != BlackboxType::mailbox)
    {
        return;
    }

    b.selectRegister = parseHexOffset(j, "SelectRegister");
    b.statusRegister = parseHexOffset(j, "StatusRegister");
    b.busyValue = parseHexOffset(j, "BusyValue");
    b.dataRegister = parseHexOffset(j, "DataRegister");
}

struct DeviceProfileEntry
{
    DeviceType deviceType;
    DeviceModel deviceModel;
    DeviceProfile profile;
};

static std::unordered_map<std::string, DeviceProfileEntry> deviceProfiles;

static void parseRegisterSections(DeviceProfile& profile, const json& j)
{
    if (j.contains("InventoryRegisters"))
    {
        profile.inventoryRegisters =
            j["InventoryRegisters"].get<std::vector<InventoryRegister>>();
    }
    if (j.contains("SensorRegisters"))
    {
        profile.sensorRegisters =
            j["SensorRegisters"].get<std::vector<SensorRegister>>();
        validateUnique(profile.sensorRegisters, "sensor register name",
                       [](const SensorRegister& r) { return r.name; });
    }
    if (j.contains("StatusRegisters"))
    {
        profile.statusRegisters = parseStatusRegisters(j["StatusRegisters"]);
    }
    if (j.contains("MetricRegisters"))
    {
        profile.metricRegisters =
            j["MetricRegisters"].get<std::vector<MetricRegister>>();
        validateUnique(profile.metricRegisters, "metric register name",
                       [](const MetricRegister& r) { return r.name; });
    }
    if (j.contains("FirmwareRegisters"))
    {
        profile.firmwareRegisters =
            j["FirmwareRegisters"].get<std::vector<FirmwareRegister>>();
    }
    if (j.contains("ConfigRegisters"))
    {
        profile.configRegisters =
            j["ConfigRegisters"].get<std::vector<ConfigRegister>>();
    }
    if (j.contains("Blackbox"))
    {
        profile.blackbox = j["Blackbox"].get<Blackbox>();
    }
}

static auto parseProfileEntry(const std::filesystem::path& path)
    -> DeviceProfileEntry
{
    std::ifstream file(path);
    if (!file.is_open())
    {
        throw std::runtime_error("Failed to open profile: " + path.string());
    }

    auto j = json::parse(file);

    DeviceProfileEntry entry;
    entry.deviceType = lookupEnum(
        deviceTypeMap, j.at("DeviceType").get<std::string>(), "DeviceType");
    entry.deviceModel = lookupEnum(
        deviceModelMap, j.at("DeviceModel").get<std::string>(), "DeviceModel");

    entry.profile.probeRegister = j.at("ProbeRegister").get<ProbeRegister>();

    entry.profile.parity =
        lookupEnum(parityMap, j.at("Parity").get<std::string>(), "Parity");
    entry.profile.baudRate = j.at("BaudRate").get<uint32_t>();
    entry.profile.timeout = parseTimeout(j);

    parseRegisterSections(entry.profile, j);

    return entry;
}

static auto findEntry(std::string_view type) -> const DeviceProfileEntry&
{
    auto key = std::string(type);
    auto it = deviceProfiles.find(key);
    if (it != deviceProfiles.end())
    {
        return it->second;
    }

    auto path = std::filesystem::path(profileDir) / (key + ".json");
    auto [inserted,
          success] = deviceProfiles.emplace(key, parseProfileEntry(path));
    if (!success)
    {
        throw std::runtime_error("Failed to cache profile: " + key);
    }
    return inserted->second;
}

auto getDeviceProfile(std::string_view type) -> const DeviceProfile&
{
    return findEntry(type).profile;
}

auto getDeviceType(std::string_view type) -> DeviceType
{
    return findEntry(type).deviceType;
}

auto getDeviceModel(std::string_view type) -> DeviceModel
{
    return findEntry(type).deviceModel;
}

auto getProfileNames() -> std::vector<std::string>
{
    std::vector<std::string> names;
    for (const auto& entry : std::filesystem::directory_iterator(profileDir))
    {
        if (entry.path().extension() == ".json")
        {
            names.emplace_back(entry.path().stem().string());
        }
    }
    return names;
}

} // namespace phosphor::modbus::rtu::profile
