#include "modbus_server_tester.hpp"

#include "modbus/modbus.hpp"
#include "modbus/modbus_commands.hpp"
#include "modbus/modbus_exception.hpp"

#include <sys/eventfd.h>
#include <unistd.h>

#include <phosphor-logging/lg2.hpp>
#include <sdbusplus/async.hpp>

#include <algorithm>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

namespace phosphor::modbus::test
{

PHOSPHOR_LOG2_USING;

namespace RTUIntf = phosphor::modbus::rtu;
using namespace std::literals;

constexpr uint8_t readHoldingRegistersFunctionCode = 0x3;
constexpr uint8_t readHoldingRegistersErrorFunctionCode = 0x83;
constexpr uint8_t readFileRecordFunctionCode = 0x14;
constexpr uint8_t readFileRecordErrorFunctionCode = 0x94;
constexpr uint8_t fileRecordReferenceType = 0x6;
constexpr size_t fileSubRequestLength = 7;
constexpr uint8_t writeSingleRegisterFunctionCode = 0x6;
constexpr uint8_t writeSingleRegisterErrorFunctionCode = 0x86;
constexpr uint8_t writeMultipleRegistersFunctionCode = 0x10;
constexpr uint8_t writeMultipleRegistersErrorFunctionCode = 0x90;

ServerTester::ServerTester(int fd) : fd(fd)
{
    stopFd = eventfd(0, EFD_NONBLOCK);
    EXPECT_NE(stopFd, -1) << "Failed to create stop eventfd: "
                          << strerror(errno);
}

ServerTester::~ServerTester()
{
    if (stopFd != -1)
    {
        close(stopFd);
    }
}

auto ServerTester::stop() -> void
{
    uint64_t value = 1;
    // Best-effort wake of a blocked select(); return value intentionally
    // ignored.
    [[maybe_unused]] auto ret = write(stopFd, &value, sizeof(value));
}

auto ServerTester::processRequestsInternal() -> void
{
    MessageIntf request;

    auto ret = read(fd, request.raw.data(), request.raw.size());
    // Request message need to be at least 4 bytes long - address(1),
    // function code(1), ..., CRC(2)
    if (ret < 4)
    {
        error("Invalid Server message size {SIZE}, drop it", "SIZE", ret);
        return;
    }

    MessageIntf response;
    bool segmentedResponse = false;
    processMessage(request, ret, response, segmentedResponse);

    if (!segmentedResponse)
    {
        ret = write(fd, response.raw.data(), response.len);
        if (ret < 0)
        {
            error("Failed to send response {ERROR}", "ERROR", strerror(errno));
        }
        return;
    }

    // Segmented response
    ret = write(fd, response.raw.data(), response.len - 2);
    if (ret < 0)
    {
        error("Failed to send 1st segment response {ERROR}", "ERROR",
              strerror(errno));
        return;
    }

    debug("First segment sent successfully");

    ret = write(fd, response.raw.data() + response.len - 2, 2);
    if (ret < 0)
    {
        error("Failed to send 2nd segment response {ERROR}", "ERROR",
              strerror(errno));
        return;
    }

    debug("Second segment sent successfully");
}

auto ServerTester::processRequests() -> void
{
    fd_set readFds;
    FD_ZERO(&readFds);
    FD_SET(fd, &readFds);
    FD_SET(stopFd, &readFds);

    struct timeval timeout;
    timeout.tv_sec = 0;
    timeout.tv_usec = 500000;

    int maxFd = std::max(fd, stopFd);
    int readyFds = select(maxFd + 1, &readFds, nullptr, nullptr, &timeout);

    if (readyFds == -1)
    {
        // Error handling
        error("Error in select {ERROR}", "ERROR", strerror(errno));
    }
    else if (readyFds == 0)
    {
        // Timeout occurred, no data to read
        warning("Timeout occurred, no data to read");
    }
    else
    {
        if (FD_ISSET(stopFd, &readFds))
        {
            // Stop requested on teardown; return so the server loop can
            // observe the exit flag and terminate promptly.
            return;
        }
        if (FD_ISSET(fd, &readFds))
        {
            // Data is available to read
            processRequestsInternal();
        }
    }
}

void ServerTester::processMessage(MessageIntf& request, size_t requestSize,
                                  MessageIntf& response,
                                  bool& segmentedResponse)
{
    EXPECT_EQ(request.address, testDeviceAddress) << "Invalid device address";

    totalRequestCount++;

    switch (request.functionCode)
    {
        case readHoldingRegistersFunctionCode:
            processReadHoldingRegisters(request, requestSize, response,
                                        segmentedResponse);
            break;
        case readFileRecordFunctionCode:
            processReadFileRecord(request, requestSize, response);
            break;
        case writeSingleRegisterFunctionCode:
            processWriteSingleRegister(request, requestSize, response);
            break;
        case writeMultipleRegistersFunctionCode:
            processWriteMultipleRegisters(request, requestSize, response);
            break;
        default:
            FAIL() << "Server received unknown request function code "
                   << request.functionCode;
            break;
    }
}

static inline void checkRequestSize(size_t requestSize, size_t expectedSize)
{
    EXPECT_EQ(requestSize, expectedSize) << "Invalid request size";
}

void ServerTester::buildErrorResponse(MessageIntf& request,
                                      MessageIntf& response,
                                      RTUIntf::ModbusExceptionCode code)
{
    response << request.raw[0] << (uint8_t)readHoldingRegistersErrorFunctionCode
             << uint8_t(code);
    response.appendCRC();
}

bool ServerTester::processExceptionVariant(
    MessageIntf& request, uint16_t registerOffset, MessageIntf& response,
    bool& segmentedResponse)
{
    constexpr auto code = RTUIntf::ModbusExceptionCode::slaveDeviceBusy;

    switch (registerOffset)
    {
        case testSegmentedExceptionRegister:
            // Sent as addr, func, code and then the CRC.
            buildErrorResponse(request, response, code);
            segmentedResponse = true;
            return true;
        case testTrailingBytesExceptionRegister:
            buildErrorResponse(request, response, code);
            response << uint8_t(0xde) << uint8_t(0xad);
            return true;
        case testBadCRCExceptionRegister:
            buildErrorResponse(request, response, code);
            response.raw[response.len - 1] ^= 0xff;
            return true;
        case testTruncatedExceptionRegister:
            response << request.raw[0]
                     << (uint8_t)readHoldingRegistersErrorFunctionCode
                     << uint8_t(code);
            return true;
        case testMismatchedExceptionRegister:
            response << request.raw[0]
                     << (uint8_t)writeSingleRegisterErrorFunctionCode
                     << uint8_t(code);
            response.appendCRC();
            return true;
        default:
            return false;
    }
}

void ServerTester::processReadHoldingRegisters(
    MessageIntf& request, size_t requestSize, MessageIntf& response,
    bool& segmentedResponse)
{
    constexpr size_t expectedRequestSize = 8;

    if (requestSize != expectedRequestSize)
    {
        FAIL() << "Invalid readHoldingRegisters request size:" << requestSize
               << ", drop it";
        return;
    }

    // NOTE: This code deliberately avoids using any packing helpers from
    // message.hpp. This ensures that message APIs are tested as intended on the
    // client side.
    uint16_t registerOffset = request.raw[2] << 8 | request.raw[3];
    uint16_t registerCount = request.raw[4] << 8 | request.raw[5];

    readCountByOffset[registerOffset]++;

    if (processExceptionVariant(request, registerOffset, response,
                                segmentedResponse))
    {
        return;
    }

    if (registerOffset == testFailureReadHoldingRegister)
    {
        buildErrorResponse(request, response,
                           RTUIntf::ModbusExceptionCode::illegalFunctionCode);
    }
    else if (registerOffset + registerCount > testIllegalDataAddressRegister &&
             registerOffset <= testIllegalDataAddressRegister)
    {
        // The requested register range overlaps the illegal data address
        buildErrorResponse(request, response,
                           RTUIntf::ModbusExceptionCode::illegalDataAddress);
    }
    else if (registerOffset == testMailboxSelectRegister ||
             registerOffset == testMailboxStatusRegister ||
             registerOffset == testMailboxDataRegister)
    {
        processMailboxRead(request, registerOffset, response);
    }
    else if (registerOffset == testFlakyReadHoldingRegisterOffset)
    {
        processFlakyRegister(request, registerCount, response);
    }
    else
    {
        processSuccessfulRead(request, registerOffset, registerCount, response,
                              segmentedResponse);
    }
}

bool ServerTester::collectFileGroups(MessageIntf& request, size_t subRequests,
                                     MessageIntf& response,
                                     std::vector<FileGroup>& groups)
{
    for (size_t i = 0; i < subRequests; i++)
    {
        const uint8_t* sub = &request.raw[3 + (i * fileSubRequestLength)];
        EXPECT_EQ(sub[0], fileRecordReferenceType) << "Invalid reference type";

        uint16_t fileNumber = sub[1] << 8 | sub[2];
        uint16_t recordNumber = sub[3] << 8 | sub[4];
        uint16_t recordCount = sub[5] << 8 | sub[6];

        if (fileNumber == testFailureFileNumber)
        {
            response << request.raw[0]
                     << (uint8_t)readFileRecordErrorFunctionCode
                     << uint8_t(
                            RTUIntf::ModbusExceptionCode::illegalDataAddress);
            response.appendCRC();
            return false;
        }

        EXPECT_EQ(fileNumber, testFileNumber) << "Invalid file number";
        if (recordNumber + recordCount > testFileRecord.size())
        {
            ADD_FAILURE() << "Read past the end of the file:" << recordNumber
                          << "+" << recordCount;
            return false;
        }
        groups.emplace_back(recordNumber, recordCount);
    }

    return true;
}

void ServerTester::processReadFileRecord(
    MessageIntf& request, size_t requestSize, MessageIntf& response)
{
    // addr(1), func(1), bytecount(1), <7 * records>, crc(2)
    constexpr size_t overhead = 5;

    uint8_t byteCount = request.raw[2];
    if (requestSize != overhead + byteCount ||
        byteCount % fileSubRequestLength != 0)
    {
        FAIL() << "Invalid readFileRecord request size:" << requestSize
               << " for byte count " << int(byteCount) << ", drop it";
        return;
    }

    // Collect the sub requests first, so an error response is not appended to
    // a partly built one.
    std::vector<FileGroup> groups;
    if (!collectFileGroups(request, byteCount / fileSubRequestLength, response,
                           groups))
    {
        return;
    }

    uint8_t dataLength = 0;
    for (const auto& [recordNumber, recordCount] : groups)
    {
        dataLength += 2 + (2 * recordCount);
    }

    response << request.raw[0] << request.raw[1] << dataLength;
    for (const auto& [recordNumber, recordCount] : groups)
    {
        response << uint8_t(1 + (2 * recordCount))
                 << uint8_t(fileRecordReferenceType);
        for (size_t i = 0; i < recordCount; i++)
        {
            response << uint16_t(testFileRecord[recordNumber + i]);
        }
    }
    response.appendCRC();
}

void ServerTester::processSuccessfulRead(
    MessageIntf& request, uint16_t registerOffset, uint16_t registerCount,
    MessageIntf& response, bool& segmentedResponse)
{
    auto expectedResponseIter = testReadHoldingRegisterMap.find(registerOffset);
    if (expectedResponseIter == testReadHoldingRegisterMap.end())
    {
        FAIL() << "Invalid register offset:" << registerOffset;
        return;
    }

    checkRequestSize(registerCount, std::get<0>(expectedResponseIter->second));

    auto& expectedResponse = std::get<1>(expectedResponseIter->second);

    response << request.raw[0] << request.raw[1] << uint8_t(2 * registerCount);
    for (size_t i = 0; i < registerCount; i++)
    {
        response << uint16_t(expectedResponse[i]);
    }
    response.appendCRC();

    segmentedResponse =
        (registerOffset == testSuccessReadHoldingRegisterSegmentedOffset);
}

uint32_t ServerTester::readCount(uint16_t offset) const
{
    auto it = readCountByOffset.find(offset);
    return it == readCountByOffset.end() ? 0 : it->second;
}

void ServerTester::processWriteSingleRegister(
    MessageIntf& request, size_t requestSize, MessageIntf& response)
{
    // addr(1), func(1), offset(2), value(2), crc(2)
    constexpr size_t expectedRequestSize = 8;
    checkRequestSize(requestSize, expectedRequestSize);

    uint16_t registerOffset = request.raw[2] << 8 | request.raw[3];
    uint16_t value = request.raw[4] << 8 | request.raw[5];

    writeRequestCount++;

    if (registerOffset == testFailureWriteSingleRegisterOffset)
    {
        response << request.raw[0]
                 << (uint8_t)writeSingleRegisterErrorFunctionCode
                 << uint8_t(RTUIntf::ModbusExceptionCode::illegalDataAddress);
        response.appendCRC();
        return;
    }

    if (registerOffset == testMailboxSelectRegister)
    {
        mailboxSection = value;
    }
    else
    {
        EXPECT_EQ(registerOffset, testSuccessWriteSingleRegisterOffset)
            << "Invalid register offset";
        EXPECT_EQ(value, testWriteSingleRegisterValue) << "Invalid value";
    }

    // The device echoes the request back.
    response << request.raw[0] << request.raw[1] << request.raw[2]
             << request.raw[3] << request.raw[4] << request.raw[5];
    response.appendCRC();
}

void ServerTester::processMailboxRead(
    MessageIntf& request, uint16_t registerOffset, MessageIntf& response)
{
    std::vector<uint16_t> values;

    if (registerOffset == testMailboxSelectRegister)
    {
        values = {mailboxSection};
    }
    else if (registerOffset == testMailboxStatusRegister)
    {
        // One section is left loading, so a read of it never comes ready.
        values = {mailboxSection == testMailboxBusySection
                      ? testMailboxBusyValue
                      : uint16_t(0)};
    }
    else
    {
        values = testMailboxData(mailboxSection);
    }

    response << request.raw[0] << request.raw[1] << uint8_t(2 * values.size());
    for (auto value : values)
    {
        response << value;
    }
    response.appendCRC();
}

void ServerTester::processWriteMultipleRegisters(
    MessageIntf& request, size_t requestSize, MessageIntf& response)
{
    // NOTE: This code deliberately avoids using any packing helpers from
    // message.hpp. This ensures that message APIs are tested as intended on the
    // client side.
    uint16_t registerOffset = request.raw[2] << 8 | request.raw[3];
    uint16_t registerCount = request.raw[4] << 8 | request.raw[5];
    uint8_t byteCount = request.raw[6];

    // addr(1), func(1), offset(2), count(2), bytecount(1), data, crc(2)
    const size_t expectedRequestSize = 9 + (2 * registerCount);
    checkRequestSize(requestSize, expectedRequestSize);
    EXPECT_EQ(byteCount, 2 * registerCount) << "Invalid byte count";

    writeRequestCount++;

    if (registerOffset == testFailureWriteMultipleRegistersOffset)
    {
        response << request.raw[0]
                 << (uint8_t)writeMultipleRegistersErrorFunctionCode
                 << uint8_t(RTUIntf::ModbusExceptionCode::illegalDataAddress);
        response.appendCRC();
        return;
    }

    if (registerOffset == testFlakyWriteMultipleRegistersOffset)
    {
        flakyWriteRequestCount++;
        if (flakyWriteRequestCount % 2 == 1)
        {
            // Odd (first) requests fail, retry succeeds
            response << request.raw[0]
                     << (uint8_t)writeMultipleRegistersErrorFunctionCode
                     << uint8_t(
                            RTUIntf::ModbusExceptionCode::illegalFunctionCode);
            response.appendCRC();
            return;
        }
    }
    else if (registerOffset == testSuccessWriteMultipleRegistersOffset)
    {
        // Verify the streamed register data matches what the client encoded
        for (size_t i = 0; i < registerCount; i++)
        {
            uint16_t value = request.raw[7 + (2 * i)] << 8 |
                             request.raw[8 + (2 * i)];
            EXPECT_EQ(value, testWriteMultipleRegistersData[i])
                << "Invalid register data at index " << i;
        }
    }

    // Success: echo back addr, func, offset and count
    response << request.raw[0] << request.raw[1] << request.raw[2]
             << request.raw[3] << request.raw[4] << request.raw[5];
    response.appendCRC();
}

void ServerTester::processFlakyRegister(
    MessageIntf& request, uint16_t registerCount, MessageIntf& response)
{
    flakyRegisterRequestCount++;
    if (flakyRegisterRequestCount % 2 == 0)
    {
        // Even requests fail
        response << request.raw[0]
                 << (uint8_t)readHoldingRegistersErrorFunctionCode
                 << uint8_t(RTUIntf::ModbusExceptionCode::illegalFunctionCode);
    }
    else
    {
        // Odd requests succeed
        response << request.raw[0] << request.raw[1]
                 << uint8_t(2 * registerCount);
        for (size_t i = 0; i < registerCount; i++)
        {
            response << uint16_t(0x0050);
        }
    }
    response.appendCRC();
}

} // namespace phosphor::modbus::test
