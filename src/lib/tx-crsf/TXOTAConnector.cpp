#include "TXOTAConnector.h"

#include "common.h"
#include "stubborn_sender.h"
#if defined(HAS_WM_I2C_INPUTS) && defined(WMI2C_PCAL8)
#include "WmI2cInputs.h"
#include "WmAnalogArming.h"
#endif

extern StubbornSender DataUlSender;

TXOTAConnector::TXOTAConnector()
{
    // add the devices that we know are reachable via this connector
    addDevice(CRSF_ADDRESS_CRSF_RECEIVER);
    addDevice(CRSF_ADDRESS_FLIGHT_CONTROLLER);
}

void TXOTAConnector::pumpSender()
{
    static bool transferActive = false;
    // sending is done and we need to update our flag
    if (transferActive)
    {
        // unlock buffer for msp messages
        unlockMessage();
        transferActive = false;
    }
    // we are not sending so look for next msp package
    if (!transferActive)
    {
        // if we have a new msp package start sending
        if (currentTransmissionLength > 0)
        {
            DataUlSender.SetDataToTransmit(currentTransmissionBuffer, currentTransmissionLength);
            transferActive = true;
        }
    }
}

void TXOTAConnector::resetOutputQueue()
{
    outputQueue.flush();
    currentTransmissionLength = 0;
}

void TXOTAConnector::unlockMessage()
{
    // the current msp message is sent so restore the next buffered write
    if (outputQueue.size() > 0)
    {
        outputQueue.lock();
        currentTransmissionLength = outputQueue.pop();
        outputQueue.popBytes(currentTransmissionBuffer, currentTransmissionLength);
        outputQueue.unlock();
    }
    else
    {
        // no msp message is ready to send currently
        currentTransmissionLength = 0;
    }
}

void TXOTAConnector::forwardMessage(const crsf_header_t *message)
{
    if (connectionState != connected)
        return;
    const size_t length = size_t(message->frame_size) + 2;
    if (length > ELRS_DATA_UL_BUFFER)
        return;
#if defined(HAS_WM_I2C_INPUTS) && defined(WMI2C_PCAL8)
    uint8_t merged[CRSF_MAX_PACKET_LEN];
    size_t mergedLength = 0;
    const auto result = WmI2cInputs::mergeRemoteSwitchFrame(
        reinterpret_cast<const uint8_t *>(message), length, merged, sizeof(merged), mergedLength,
        WmAnalogArming::hasFreshRemote(millis()));
    if (result == WmMultiSwitchMerge::Result::NoSpace)
        return;
    if (result == WmMultiSwitchMerge::Result::Rewritten)
    {
        queueMessage(merged, mergedLength);
        return;
    }
#endif
    queueMessage(reinterpret_cast<const uint8_t *>(message), length);
}

#if defined(HAS_WM_I2C_INPUTS) && defined(WMI2C_PCAL8)
void TXOTAConnector::forwardLocalSwitchMessage(const crsf_header_t *message)
{
    const size_t length = size_t(message->frame_size) + 2;
    if (connectionState == connected && length <= ELRS_DATA_UL_BUFFER)
        queueMessage(reinterpret_cast<const uint8_t *>(message), length);
}
#endif

void TXOTAConnector::queueMessage(const uint8_t *data, uint8_t length)
{
    if (currentTransmissionLength == 0)
    {
        for (uint8_t i = 0; i < length; i++)
        {
            currentTransmissionBuffer[i] = data[i];
        }
        currentTransmissionLength = length;
    }
    // store all write-requests since an update does send multiple writes
    else
    {
        outputQueue.lock();
        if (outputQueue.ensure(length + 1))
        {
            outputQueue.push(length);
            outputQueue.pushBytes(data, length);
        }
        outputQueue.unlock();
    }
}
