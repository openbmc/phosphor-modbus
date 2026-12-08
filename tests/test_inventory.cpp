#include "config/allowed_devices.hpp"
#include "device/device_factory.hpp"
#include "inventory/modbus_inventory.hpp"
#include "modbus_server_tester.hpp"
#include "port/base_port.hpp"
#include "test_base.hpp"

#include <unistd.h>

#include <xyz/openbmc_project/Inventory/Decorator/Asset/client.hpp>
#include <xyz/openbmc_project/Inventory/Decorator/Revision/client.hpp>
#include <xyz/openbmc_project/Inventory/Item/Chassis/client.hpp>

#include <filesystem>
#include <string>

#include <gtest/gtest.h>

using namespace std::literals;
using namespace testing;
using AssetClientIntf =
    sdbusplus::client::xyz::openbmc_project::inventory::decorator::Asset<>;
using RevisionClientIntf =
    sdbusplus::client::xyz::openbmc_project::inventory::decorator::Revision<>;
using ChassisClientIntf =
    sdbusplus::client::xyz::openbmc_project::inventory::item::Chassis<>;

namespace ModbusIntf = phosphor::modbus::rtu;
namespace ProfileIntf = phosphor::modbus::rtu::profile;
namespace PortIntf = phosphor::modbus::rtu::port;
namespace PortConfigIntf = PortIntf::config;
using DeviceIntf = phosphor::modbus::rtu::device::DeviceFactory;
namespace InventoryIntf = phosphor::modbus::rtu::inventory;

class MockPort : public PortIntf::BasePort
{
  public:
    MockPort(sdbusplus::async::context& ctx,
             const PortConfigIntf::Config& config,
             const std::string& devicePath) : BasePort(ctx, config, devicePath)
    {}
};

class InventoryTest : public BaseTest
{
  public:
    static constexpr const char* clientPathPrefix =
        "/tmp/ttyInventoryTestPort0";
    static constexpr const char* serverPathPrefix =
        "/tmp/ttyInventoryTestPort1";
    static constexpr const auto deviceName = "Test1";
    static constexpr auto serviceName = "xyz.openbmc_project.TestModbusRTU";
    PortConfigIntf::Config portConfig;
    const std::string allowedDevicesDir =
        "/tmp/phosphor-modbus-test-inventory-" + std::to_string(getpid());
    ModbusIntf::config::AllowedDevices allowedDevices;

    InventoryTest() :
        BaseTest(clientPathPrefix, serverPathPrefix, serviceName),
        allowedDevices(ctx, allowedDevicesDir)
    {
        portConfig.name = "TestPort1";
        portConfig.portMode = PortConfigIntf::PortMode::rs485;
        portConfig.baudRate = 115200;
        portConfig.rtsDelay = 1;
        portConfig.timeout = std::chrono::microseconds(300000);
    }

    void TearDown() override
    {
        std::filesystem::remove_all(allowedDevicesDir);
        BaseTest::TearDown();
    }

    auto createDevice(
        const ProfileIntf::DeviceProfile& profile,
        std::chrono::seconds dormantPeriod = std::chrono::seconds(0))
        -> std::pair<std::unique_ptr<MockPort>,
                     std::unique_ptr<InventoryIntf::Device>>
    {
        ModbusIntf::config::Config baseConfig = {
            .name = deviceName,
            .type = "TestDevice",
            .address = TestIntf::testDeviceAddress,
            .serialPort = portConfig.name,
            .parentInventoryPath = sdbusplus::object_path("/"),
            .inventoryPath = sdbusplus::object_path(
                std::string(DeviceIntf::chassisInventoryPath) + "/" +
                deviceName),
            .profile = profile,
            .pollRate = 1s,
        };

        auto mockPort =
            std::make_unique<MockPort>(ctx, portConfig, clientDevicePath);

        auto device = std::make_unique<InventoryIntf::Device>(
            ctx, baseConfig, *mockPort, allowedDevices, nullptr, dormantPeriod);

        return {std::move(mockPort), std::move(device)};
    }

    // Profile with a valid register for successful probes
    ProfileIntf::DeviceProfile testProfile = {
        .parity = ModbusIntf::Parity::none,
        .baudRate = 115200,
        .probeRegister = {.offset =
                              TestIntf::testReadHoldingRegisterModelOffset,
                          .size = TestIntf::testReadHoldingRegisterModelCount,
                          .expectedValue = std::string("RDF040DSS5190")},
        .inventoryRegisters =
            {{.type = ProfileIntf::InventoryDataType::model,
              .offset = TestIntf::testReadHoldingRegisterModelOffset,
              .size = TestIntf::testReadHoldingRegisterModelCount},
             {.type = ProfileIntf::InventoryDataType::partNumber,
              .offset = TestIntf::testReadHoldingRegisterIntInventoryOffset,
              .size = TestIntf::testReadHoldingRegisterIntInventoryCount,
              .format = ProfileIntf::InventoryFormat::integer},
             {.type = ProfileIntf::InventoryDataType::hardwareRevision,
              .offset = TestIntf::testReadHoldingRegisterHardwareRevisionOffset,
              .size = TestIntf::testReadHoldingRegisterHardwareRevisionCount}},
        .sensorRegisters = {},
        .statusRegisters = {},
        .metricRegisters = {},
        .firmwareRegisters = {},
    };

    // Profile with a register that causes probe failure
    ProfileIntf::DeviceProfile failProfile = {
        .parity = ModbusIntf::Parity::none,
        .baudRate = 115200,
        .probeRegister = {.offset = TestIntf::testFailureReadHoldingRegister,
                          .size = 0x1,
                          .expectedValue = uint64_t(0)},
        .inventoryRegisters = {{.type = ProfileIntf::InventoryDataType::unknown,
                                .offset =
                                    TestIntf::testFailureReadHoldingRegister,
                                .size = 0x1}},
        .sensorRegisters = {},
        .statusRegisters = {},
        .metricRegisters = {},
        .firmwareRegisters = {},
    };

    // Profile with a flaky register that alternates success/failure
    ProfileIntf::DeviceProfile flakyProfile = {
        .parity = ModbusIntf::Parity::none,
        .baudRate = 115200,
        .probeRegister = {.offset =
                              TestIntf::testFlakyReadHoldingRegisterOffset,
                          .size = TestIntf::testFlakyReadHoldingRegisterCount,
                          .expectedValue = uint64_t(0x0050)},
        .inventoryRegisters =
            {{.type = ProfileIntf::InventoryDataType::unknown,
              .offset = TestIntf::testFlakyReadHoldingRegisterOffset,
              .size = TestIntf::testFlakyReadHoldingRegisterCount}},
        .sensorRegisters = {},
        .statusRegisters = {},
        .metricRegisters = {},
        .firmwareRegisters = {},
    };

    // Profile with a null-padded string probe value: "AB" with trailing nulls
    ProfileIntf::DeviceProfile nullPaddedProfile = {
        .parity = ModbusIntf::Parity::none,
        .baudRate = 115200,
        .probeRegister =
            {.offset = TestIntf::testReadHoldingRegisterNullPaddedOffset,
             .size = TestIntf::testReadHoldingRegisterNullPaddedCount,
             .expectedValue = std::string("AB")},
        .inventoryRegisters = {},
        .sensorRegisters = {},
        .statusRegisters = {},
        .metricRegisters = {},
        .firmwareRegisters = {},
    };

    // Profile where the read succeeds but value doesn't match
    ProfileIntf::DeviceProfile mismatchProfile = {
        .parity = ModbusIntf::Parity::none,
        .baudRate = 115200,
        .probeRegister = {.offset =
                              TestIntf::testReadHoldingRegisterModelOffset,
                          .size = TestIntf::testReadHoldingRegisterModelCount,
                          .expectedValue = std::string("XXXXXX")},
        .inventoryRegisters = {},
        .sensorRegisters = {},
        .statusRegisters = {},
        .metricRegisters = {},
        .firmwareRegisters = {},
    };

    auto checkInventoryObjectExists(const std::string& objPath)
        -> sdbusplus::async::task<bool>
    {
        try
        {
            co_await AssetClientIntf(ctx)
                .service(serviceName)
                .path(objPath)
                .properties();
            co_return true;
        }
        catch (...)
        {
            co_return false;
        }
    }

    auto testInventoryObjectCreation(std::string objPath)
        -> sdbusplus::async::task<void>
    {
        auto devicePair = createDevice(testProfile);
        auto& inventoryDevice = devicePair.second;

        // Start probing in a concurrent coroutine
        ctx.spawn(inventoryDevice->startProbing());

        // Poll until the inventory D-Bus object is created
        while (!(co_await checkInventoryObjectExists(objPath)))
        {
            co_await sdbusplus::async::sleep_for(ctx, 100ms);
        }

        // Read back Asset properties from D-Bus
        auto assetProps = co_await AssetClientIntf(ctx)
                              .service(serviceName)
                              .path(objPath)
                              .properties();

        EXPECT_EQ(assetProps.model, TestIntf::testReadHoldingRegisterModelStr)
            << "Model mismatch";
        EXPECT_EQ(assetProps.part_number, "42")
            << "Integer format PartNumber mismatch";
        EXPECT_EQ(assetProps.serial_number, "") << "Serial number mismatch";

        auto revision = co_await RevisionClientIntf(ctx)
                            .service(serviceName)
                            .path(objPath)
                            .version();
        EXPECT_EQ(revision,
                  TestIntf::testReadHoldingRegisterHardwareRevisionStr);

        // Read back Chassis properties from D-Bus
        auto chassisProps = co_await ChassisClientIntf(ctx)
                                .service(serviceName)
                                .path(objPath)
                                .properties();

        using ChassisType = ChassisClientIntf::ChassisType;
        EXPECT_EQ(chassisProps.type, ChassisType::Module)
            << "Chassis type mismatch";

        // Stop probing and wait for the coroutine to stop before the
        // device is destroyed
        inventoryDevice->requestStop();
        while (!inventoryDevice->isStopped())
        {
            co_await sdbusplus::async::sleep_for(ctx, 1s);
        }

        co_return;
    }

    auto testDormantSkippedAndExpires() -> sdbusplus::async::task<void>
    {
        constexpr auto testDormantPeriod = std::chrono::seconds(1);

        auto devicePair = createDevice(failProfile, testDormantPeriod);
        auto& inventoryDevice = devicePair.second;

        // Device should not be dormant initially
        EXPECT_FALSE(inventoryDevice->isDormant());

        // First probe fails, device should be marked dormant
        co_await inventoryDevice->probeDevice();
        EXPECT_TRUE(inventoryDevice->isDormant())
            << "Device should be dormant after failed probe";

        // Second probe should skip (device is dormant, no server request)
        auto countBeforeDormantProbe = serverTester->totalRequestCount.load();
        co_await inventoryDevice->probeDevice();
        EXPECT_TRUE(inventoryDevice->isDormant())
            << "Device should still be dormant";
        EXPECT_EQ(serverTester->totalRequestCount.load(),
                  countBeforeDormantProbe)
            << "Server should not receive a request for dormant device";

        // Wait for dormant period to expire
        co_await sdbusplus::async::sleep_for(
            ctx, testDormantPeriod + std::chrono::seconds(1));

        // Third probe should clear dormant state and re-probe
        auto countBeforeReprobe = serverTester->totalRequestCount.load();
        co_await inventoryDevice->probeDevice();
        // Device gets re-probed, fails again, so it's dormant again
        EXPECT_TRUE(inventoryDevice->isDormant())
            << "Device should be dormant again after re-probe failure";
        EXPECT_GT(serverTester->totalRequestCount.load(), countBeforeReprobe)
            << "Server should receive a request after dormant period expires";

        co_return;
    }
};

TEST_F(InventoryTest, TestAddInventoryObject)
{
    auto objPath =
        std::format("{}/{}", DeviceIntf::chassisInventoryPath, deviceName);

    ctx.spawn(testInventoryObjectCreation(objPath));

    ctx.spawn(sdbusplus::async::sleep_for(ctx, 5s) |
              sdbusplus::async::execution::then([&]() { ctx.request_stop(); }));

    ctx.run();
}

// Verify that a failed probe does not create an inventory object on D-Bus.
TEST_F(InventoryTest, TestNonRespondingAddressNoInventoryObject)
{
    auto testProbe = [&]() -> sdbusplus::async::task<void> {
        auto devicePair = createDevice(failProfile);
        auto& inventoryDevice = devicePair.second;

        co_await inventoryDevice->startProbing();

        auto objPath =
            std::format("{}/{}", DeviceIntf::chassisInventoryPath, deviceName);

        EXPECT_FALSE(co_await checkInventoryObjectExists(objPath))
            << "Inventory object should not exist for failed probe";

        co_return;
    };

    ctx.spawn(testProbe());

    ctx.spawn(sdbusplus::async::sleep_for(ctx, 3s) |
              sdbusplus::async::execution::then([&]() { ctx.request_stop(); }));

    ctx.run();
}

// Verify the dormant state machine: a failed probe for an undiscovered address
// marks it dormant, subsequent probes skip it without hitting the bus, and
// after the dormant period expires the address becomes eligible for probing
// again.
TEST_F(InventoryTest, TestDormantDeviceSkippedAndExpires)
{
    ctx.spawn(testDormantSkippedAndExpires());

    ctx.spawn(sdbusplus::async::sleep_for(ctx, 3s) |
              sdbusplus::async::execution::then([&]() { ctx.request_stop(); }));

    ctx.run();
}

// Verify that a previously discovered device is never marked dormant. Uses a
// flaky register that alternates success/failure to simulate a device that
// goes offline and comes back. The device should be removed on failure but
// remain eligible for immediate re-probing (not dormant).
TEST_F(InventoryTest, TestDiscoveredDeviceNotMarkedDormant)
{
    auto testProbe = [&]() -> sdbusplus::async::task<void> {
        auto devicePair = createDevice(flakyProfile);
        auto& inventoryDevice = devicePair.second;

        // 1st probe succeeds - device discovered
        co_await inventoryDevice->probeDevice();
        EXPECT_FALSE(inventoryDevice->isDormant())
            << "Device should not be dormant after successful probe";

        // 2nd probe fails - device removed but NOT dormant
        co_await inventoryDevice->probeDevice();
        EXPECT_FALSE(inventoryDevice->isDormant())
            << "Previously discovered device should not be marked dormant";

        // 3rd probe succeeds - device re-discovered
        co_await inventoryDevice->probeDevice();
        EXPECT_FALSE(inventoryDevice->isDormant())
            << "Device should not be dormant after re-discovery";

        co_return;
    };

    ctx.spawn(testProbe());

    ctx.spawn(sdbusplus::async::sleep_for(ctx, 1s) |
              sdbusplus::async::execution::then([&]() { ctx.request_stop(); }));

    ctx.run();
}

// Verify that a successful register read with a mismatched probe value
// does not create an inventory object.
TEST_F(InventoryTest, TestProbeValueMismatchNoInventoryObject)
{
    auto testProbe = [&]() -> sdbusplus::async::task<void> {
        auto devicePair = createDevice(mismatchProfile);
        auto& inventoryDevice = devicePair.second;

        co_await inventoryDevice->probeDevice();

        auto objPath =
            std::format("{}/{}", DeviceIntf::chassisInventoryPath, deviceName);

        EXPECT_FALSE(co_await checkInventoryObjectExists(objPath))
            << "Inventory object should not exist when probe value mismatches";

        co_return;
    };

    ctx.spawn(testProbe());

    ctx.spawn(sdbusplus::async::sleep_for(ctx, 1s) |
              sdbusplus::async::execution::then([&]() { ctx.request_stop(); }));

    ctx.run();
}

// Verify that probe matching correctly strips multiple trailing null bytes
// from register data when comparing against the expected string value.
TEST_F(InventoryTest, TestProbeNullPaddedStringMatch)
{
    auto testProbe = [&]() -> sdbusplus::async::task<void> {
        auto devicePair = createDevice(nullPaddedProfile);
        auto& inventoryDevice = devicePair.second;

        co_await inventoryDevice->probeDevice();

        // Device should not be dormant — probe value "AB" should match
        // after stripping nulls from {0x4142, 0x0000, 0x0000, 0x0000}
        EXPECT_FALSE(inventoryDevice->isDormant())
            << "Null-padded probe should match after stripping nulls";

        co_return;
    };

    ctx.spawn(testProbe());

    ctx.spawn(sdbusplus::async::sleep_for(ctx, 1s) |
              sdbusplus::async::execution::then([&]() { ctx.request_stop(); }));

    ctx.run();
}

// Verify that calling requestStop() causes the probing coroutine to exit,
// sets isStopped() to true, and cleans up the inventory D-Bus object.
TEST_F(InventoryTest, TestStopDeviceExitsAndCleansUp)
{
    auto testStop = [&]() -> sdbusplus::async::task<void> {
        auto devicePair = createDevice(testProfile);
        auto& inventoryDevice = devicePair.second;

        EXPECT_FALSE(inventoryDevice->isStopped())
            << "Device should not be stopped yet";

        // Probe once to create the inventory D-Bus object
        co_await inventoryDevice->probeDevice();

        auto objPath =
            std::format("{}/{}", DeviceIntf::chassisInventoryPath, deviceName);

        // Verify inventory object exists on D-Bus
        EXPECT_TRUE(co_await checkInventoryObjectExists(objPath))
            << "Inventory object should exist after probe";

        // Start probing loop and then stop it
        ctx.spawn(inventoryDevice->startProbing());
        inventoryDevice->requestStop();

        // Wait for coroutine to exit
        while (!inventoryDevice->isStopped())
        {
            co_await sdbusplus::async::sleep_for(ctx, 100ms);
        }

        // Verify inventory D-Bus object was cleaned up
        EXPECT_FALSE(co_await checkInventoryObjectExists(objPath))
            << "Inventory object should be removed after stop";

        co_return;
    };

    ctx.spawn(testStop());

    ctx.spawn(sdbusplus::async::sleep_for(ctx, 5s) |
              sdbusplus::async::execution::then([&]() { ctx.request_stop(); }));

    ctx.run();
}

// Verify that requestStop(true) sets the stoppedBySibling flag, and that
// restart() clears it along with all other stop/dormant state.
TEST_F(InventoryTest, TestSiblingStopAndRestart)
{
    auto devicePair = createDevice(testProfile);
    auto& inventoryDevice = devicePair.second;

    EXPECT_FALSE(inventoryDevice->isStoppedBySibling());

    inventoryDevice->requestStop(true);
    EXPECT_TRUE(inventoryDevice->isStoppedBySibling());

    inventoryDevice->restart();
    EXPECT_FALSE(inventoryDevice->isStopped());
    EXPECT_FALSE(inventoryDevice->isStoppedBySibling());
    EXPECT_FALSE(inventoryDevice->isDormant());
}

// Verify that a device stopped by a sibling can be restarted and
// successfully probe again.
TEST_F(InventoryTest, TestSiblingRestartResumesProbing)
{
    auto testRestart = [&]() -> sdbusplus::async::task<void> {
        auto devicePair = createDevice(testProfile);
        auto& inventoryDevice = devicePair.second;

        auto objPath =
            std::format("{}/{}", DeviceIntf::chassisInventoryPath, deviceName);

        // Probe once to create the inventory D-Bus object
        co_await inventoryDevice->probeDevice();

        EXPECT_TRUE(co_await checkInventoryObjectExists(objPath))
            << "Inventory object should exist after probe";

        // Start probing loop and stop as sibling
        ctx.spawn(inventoryDevice->startProbing());
        inventoryDevice->requestStop(true);
        while (!inventoryDevice->isStopped())
        {
            co_await sdbusplus::async::sleep_for(ctx, 100ms);
        }

        // Inventory object should be cleaned up on stop
        EXPECT_FALSE(co_await checkInventoryObjectExists(objPath))
            << "Inventory object should be removed after sibling stop";

        // Restart and probe directly
        inventoryDevice->restart();
        co_await inventoryDevice->probeDevice();

        // Should re-discover and re-create inventory object
        EXPECT_TRUE(co_await checkInventoryObjectExists(objPath))
            << "Inventory object should be re-created after restart";

        co_return;
    };

    ctx.spawn(testRestart());

    ctx.spawn(sdbusplus::async::sleep_for(ctx, 5s) |
              sdbusplus::async::execution::then([&]() { ctx.request_stop(); }));

    ctx.run();
}
