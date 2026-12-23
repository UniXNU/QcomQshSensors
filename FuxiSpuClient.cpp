// SPDX-License-Identifier: BSD-2-Clause-Patent
// Pure-kernel AppleSPULib ('ashd') user client for CoreMotion CLOrientationNotifier above the
// orientation HID service (0x0020/0x8a). Handles selectors 4 (open), 5 (close), and 6 (command:
// returns the 10-byte last-orientation reply and replays the current orientation event).
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOLib.h>
#include <sys/proc.h>
#include "fuxi_sensors_hid.h"

extern "C" void proc_selfname(char *buf, int size);

class FuxiSpuClient : public IOUserClient {
    OSDeclareDefaultStructors(FuxiSpuClient)
public:
    IOReturn clientClose() override {
        terminate();
        return kIOReturnSuccess;
    }

    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args, IOExternalMethodDispatch *,
                            OSObject *, void *) override {
        uint32_t word = 0;
        if (args->structureInput) {
            memcpy(&word, args->structureInput, args->structureInputSize < 4 ? args->structureInputSize : 4);
        }
        const uint32_t room = args->structureOutput ? args->structureOutputSize : 0;

        static uint32_t logged;
        if (__atomic_fetch_add(&logged, 1u, __ATOMIC_RELAXED) < 24u) {
            char name[20] = {};
            proc_selfname(name, sizeof name);
            printf("[qsh-spu] %s sel %u scalars %u (%#llx) in %u (%#x) out %u\n", name, selector,
                   args->scalarInputCount, args->scalarInputCount ? (unsigned long long)args->scalarInput[0] : 0ull,
                   args->structureInputSize, word, args->structureOutputSize);
        }
        if (args->structureOutput && args->structureOutputSize) bzero(args->structureOutput, args->structureOutputSize);
        args->scalarOutputCount = 0;
        args->structureOutputSize = 0;

        if (selector < 4 || selector > 6) return kIOReturnUnsupported;
        if (selector == 6) {
            uint8_t last[9];
            if (args->structureInputSize == 1 && room >= 10 && fuxi_sensors_hid_orientation_last(last)) {
                uint8_t *out = static_cast<uint8_t *>(args->structureOutput);
                out[0] = static_cast<uint8_t>(word);
                memcpy(out + 1, last, sizeof last);
                args->structureOutputSize = 10;
            }
            fuxi_sensors_hid_orientation_replay();
        }
        return kIOReturnSuccess;
    }
};
OSDefineMetaClassAndStructors(FuxiSpuClient, IOUserClient)

extern "C" IOReturn fuxi_spu_client_open(IOService *provider, task_t task, void *security, UInt32 type,
                                         OSDictionary *properties, IOUserClient **handler) {
    FuxiSpuClient *client = OSTypeAlloc(FuxiSpuClient);
    if (!client) return kIOReturnNoMemory;
    if (!client->initWithTask(task, security, type, properties) || !client->attach(provider)) {
        client->release();
        return kIOReturnError;
    }
    if (!client->start(provider)) {
        client->detach(provider);
        client->release();
        return kIOReturnError;
    }
    *handler = client;
    return kIOReturnSuccess;
}
