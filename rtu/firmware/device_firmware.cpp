#include "device_firmware.hpp"

#include "firmware_utils.hpp"

#include <phosphor-logging/lg2.hpp>

namespace phosphor::modbus::rtu::device
{

PHOSPHOR_LOG2_USING;

static auto getRandomId() -> long int
{
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    unsigned int seed = ts.tv_nsec ^ getpid();
    srandom(seed);
    return random() % 10000;
}

static auto getObjectPath(const config::Config& config,
                          const ProfileIntf::FirmwareRegister& firmwareRegister)
    -> sdbusplus::object_path
{
    if (firmwareRegister.name.empty())
    {
        return sdbusplus::object_path(FirmwareIntf::namespace_path) /
               std::format("{}_{}", config.name, getRandomId());
    }

    return sdbusplus::object_path(FirmwareIntf::namespace_path) /
           std::format("{}_{}_{}", config.name, firmwareRegister.name,
                       getRandomId());
}

constexpr FirmwareIntf::Version::properties_t initVersion{
    "Unknown", FirmwareIntf::VersionPurpose::Other};
constexpr FirmwareIntf::Activation::properties_t initActivation{
    FirmwareIntf::Activations::NotReady,
    FirmwareIntf::RequestedActivations::None};
constexpr FirmwareIntf::Definitions::properties_t initAssociations{};

DeviceFirmware::DeviceFirmware(sdbusplus::async::context& ctx,
                               const config::Config& config,
                               PortIntf& serialPort) :
    config(config), serialPort(serialPort)
{
    for (const auto& firmwareRegister : this->config.profile.firmwareRegisters)
    {
        if (firmwareRegister.type != ProfileIntf::FirmwareRegisterType::version)
        {
            continue;
        }

        auto objectPath = getObjectPath(this->config, firmwareRegister);
        auto firmware = std::make_unique<FirmwareIntf>(
            ctx, objectPath.str.c_str(), initVersion, initActivation,
            initAssociations, FirmwareIntf::signal_action::emit_object_added);

        firmwareVersions.push_back(
            {firmwareRegister, std::move(objectPath), std::move(firmware)});
    }

    debug("Device firmware {NAME} created successfully", "NAME",
          this->config.name);
}

auto DeviceFirmware::getObjectPaths() const
    -> std::vector<sdbusplus::object_path>
{
    std::vector<sdbusplus::object_path> paths;
    paths.reserve(firmwareVersions.size());
    for (const auto& fwVersion : firmwareVersions)
    {
        paths.push_back(fwVersion.objectPath);
    }
    return paths;
}

auto DeviceFirmware::readVersionRegisters() -> sdbusplus::async::task<void>
{
    for (const auto& fwVersion : firmwareVersions)
    {
        co_await readVersionRegister(fwVersion);
    }
}

auto DeviceFirmware::readVersionRegister(const FirmwareVersion& fwVersion)
    -> sdbusplus::async::task<void>
{
    const auto& versionRegister = fwVersion.versionRegister;

    auto registers = std::vector<uint16_t>(versionRegister.size);
    auto ret = co_await serialPort.readHoldingRegisters(
        config.address, versionRegister.offset, config.profile.baudRate,
        config.profile.parity, registers, {.timeout = config.profile.timeout});
    if (ret == port::OperationStatus::busy)
    {
        co_return;
    }
    if (ret != port::OperationStatus::success)
    {
        error("Failed to read holding registers {NAME} for {DEVICE_ADDRESS}",
              "NAME", versionRegister.name, "DEVICE_ADDRESS", lg2::hex,
              config.address);
        co_return;
    }

    auto strValue = convertRegisterValue(registers, versionRegister);

    fwVersion.firmwareVersion->version(strValue);
    fwVersion.firmwareVersion->activation(
        FirmwareIntf::Activation::Activations::Active);
    auto associationList =
        std::vector<std::tuple<std::string, std::string, std::string>>{
            {"running", "ran_on", config.inventoryPath}};
    fwVersion.firmwareVersion->associations(associationList);

    debug("Firmware version {VERSION} for {NAME} at {DEVICE_ADDRESS}",
          "VERSION", strValue, "NAME", config.name, "DEVICE_ADDRESS", lg2::hex,
          config.address);
}

} // namespace phosphor::modbus::rtu::device
