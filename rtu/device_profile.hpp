#pragma once

#include "modbus/modbus.hpp"
#include "modbus_rtu_config.hpp"

#include <xyz/openbmc_project/Sensor/Value/client.hpp>

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>
#include <variant>
#include <vector>

namespace phosphor::modbus::rtu::profile
{

using SensorValueIntf =
    sdbusplus::client::xyz::openbmc_project::sensor::Value<>;

enum class InventoryDataType
{
    buildDate,
    manufacturer,
    model,
    partNumber,
    serialNumber,
    sparePartNumber,
    unknown
};

enum class InventoryFormat
{
    string,
    integer
};

struct InventoryRegister
{
    InventoryDataType type = InventoryDataType::unknown;
    uint16_t offset = 0;
    uint8_t size = 0;
    InventoryFormat format = InventoryFormat::string;
};

enum class SensorFormat
{
    fixedPoint,
    float32,
    integer,
    unknown
};

enum class SensorType
{
    fanTach,
    liquidFlow,
    power,
    pressure,
    temperature,
    voltage,
    current,
    airflow,
    altitude,
    energy,
    frequency,
    humidity,
    utilization,
    valve,
    charge,
    rotationalPosition,
    unknown
};

struct SensorRegister
{
    std::string name = "unknown";
    SensorType type = SensorType::unknown;
    uint16_t offset = 0;
    uint8_t size = 0;
    uint8_t precision = 0;
    double scale = 1.0;
    double shift = 0.0;
    bool isSigned = false;
    SensorFormat format = SensorFormat::unknown;
};

enum class StatusType
{
    controllerFailure,
    fanFailure,
    filterFailure,
    powerFault,
    pumpFailure,
    leakDetectedCritical,
    leakDetectedWarning,
    sensorFailure,
    sensorReadingCritical,
    sensorReadingWarning,
    unknown
};

struct StatusBit
{
    std::string name = "unknown";
    StatusType type = StatusType::unknown;
    uint8_t bitPosition = 0;
    bool value = false;
};

struct StatusRegister
{
    std::string name = "unknown";
    uint16_t offset = 0;
    std::vector<StatusBit> bits;
};

enum class MetricType
{
    valveClosedDuration,
    valveOpenDuration,
    unknown
};

struct MetricRegister
{
    std::string name = "unknown";
    MetricType type = MetricType::unknown;
    uint16_t offset = 0;
    uint8_t size = 0;
    uint8_t precision = 0;
    double scale = 1.0;
    double shift = 0.0;
    bool isSigned = false;
    SensorFormat format = SensorFormat::unknown;
};

enum class FirmwareRegisterType
{
    version,
    update,
    unknown
};

enum class FirmwareFormat
{
    string,
    integer,
    unknown
};

struct FirmwareRegister
{
    std::string name = "unknown";
    FirmwareRegisterType type = FirmwareRegisterType::unknown;
    FirmwareFormat format = FirmwareFormat::string;
    uint16_t offset = 0;
    uint8_t size = 0;
};

enum class ConfigType
{
    // Current Unix time; written once on bring-up, or periodically with a
    // Period.
    unixTime,
    // A configured value written once on bring-up.
    init,
    unknown
};

struct ConfigRegister
{
    std::string name = "unknown";
    ConfigType type = ConfigType::unknown;
    uint16_t offset = 0;
    uint8_t size = 0;
    // Seconds between writes; nullopt means write once on bring-up
    std::optional<uint32_t> period;
    // Profile-declared default value for an "Init" register, one 16-bit word
    // per Modbus register.
    std::vector<uint16_t> defaultValue{};
};

enum class BlackboxType
{
    fileRecord,
    mailbox,
    unknown
};

/** @brief The blackbox records a device holds, and how to read them.
 *
 *  A blackbox is a set of sections, each of length registers.
 *  - fileRecord: a section is read with function 0x14.
 *  - mailbox: selectRegister is written with the section, statusRegister read
 *    until it no longer holds busyValue, then dataRegister read.
 *
 *  The mailbox registers are unset for a fileRecord blackbox. */
struct Blackbox
{
    BlackboxType type = BlackboxType::unknown;
    // File numbers, or record indices, the blackbox is made of.
    std::vector<uint16_t> sections{};
    // Registers in a section.
    uint16_t length = 0;
    uint16_t selectRegister = 0;
    uint16_t statusRegister = 0;
    uint16_t busyValue = 0;
    uint16_t dataRegister = 0;
};

enum class DeviceType
{
    batteryBackupUnit,
    capacitorBankUnit,
    flowMeter,
    heatExchanger,
    powerMonitorModule,
    powerShelf,
    powerSupplyUnit,
    reservoirPumpUnit,
    valve,
    unknown
};

enum class DeviceModel
{
    Artesyn7000552480000,
    Artesyn7000552531000,
    Artesyn7000555240000,
    BelimoEV200ARXE,
    Danfoss003Z8540,
    DeltaBBUBC100AE000,
    DeltaBBUBS723AE000,
    DeltaBBUBU123AE000,
    DeltaECD17020037,
    DeltaECD27010006,
    DeltaECD68000047,
    DeltaECD68000049,
    DeltaECD70000017,
    DeltaECD70000020,
    DeltaRDF040DSS5193E0,
    PanasonicBJA3C0002A,
    PanasonicBJBPM103A,
    PanasonicBJBSB103A,
    unknown
};

struct ProbeRegister
{
    uint16_t offset = 0;
    uint8_t size = 0;
    std::variant<uint64_t, std::string> expectedValue;
};

struct DeviceProfile
{
    Parity parity;
    uint32_t baudRate;
    // Response timeout for this device; the build default if unset.
    std::chrono::microseconds timeout = modbusRTUTimeout;
    ProbeRegister probeRegister;
    std::vector<InventoryRegister> inventoryRegisters;
    std::vector<SensorRegister> sensorRegisters;
    std::vector<StatusRegister> statusRegisters;
    std::vector<MetricRegister> metricRegisters;
    std::vector<FirmwareRegister> firmwareRegisters;
    std::vector<ConfigRegister> configRegisters{};
    std::optional<Blackbox> blackbox{};
};

/** @brief Returns the device profile for a given device type.
 *  @param type The device type string (e.g., "DeltaRDF040DSS5193E0RPU").
 *  @throws std::out_of_range if type is not found. */
auto getDeviceProfile(std::string_view type) -> const DeviceProfile&;

/** @brief Returns the DeviceType for a given interface name.
 *  @throws std::out_of_range if type is not found. */
auto getDeviceType(std::string_view type) -> DeviceType;

/** @brief Returns the DeviceModel for a given interface name.
 *  @throws std::out_of_range if type is not found. */
auto getDeviceModel(std::string_view type) -> DeviceModel;

/** @brief Returns all device profile names. */
auto getProfileNames() -> std::vector<std::string>;

} // namespace phosphor::modbus::rtu::profile
