#include "modules/utils/simpleshell/SimpleShell.h"
#include "libs/MachineControl.h"
#include "libs/StreamOutput.h"
#include "libs/utils.h"

#include <string>

static void to_stream(void *ctx, const char *data, size_t len)
{
    static_cast<StreamOutput *>(ctx)->puts(data, (int)len);
}

static void eeprom_cmd(void *, const char *, std::string parameters, StreamOutput *stream)
{
    std::string sub = shift_parameter(parameters);
    if (sub.empty()) {
        MachineControl::run_diag(MachineControl::DiagOp::EEPROM_DUMP, 0, 0, 0, to_stream, stream);
    } else if (sub == "clear") {
        if (shift_parameter(parameters) != "yes") {
            stream->printf("error:this loses the tool number, the tool length, every work offset and #501-#520; say: eeprom clear yes\r\n");
            return;
        }
        bool ok = MachineControl::erase_eeprom();
        stream->printf(ok ? "erased\r\nok\r\n" : "error:erase failed\r\n");
    } else {
        stream->printf("eeprom  - the saved tool, offsets and #501-520\r\n");
        stream->printf("eeprom clear - wipe them, needs the word yes\r\n");
    }
}

static const SimpleShell::Command k_cmds[] = {
    { "eeprom", eeprom_cmd, "eeprom [clear] - show the saved tool, offsets and #501-520; clear wipes them", SimpleShell::ACTION },
    { nullptr, nullptr, nullptr, SimpleShell::ACTION },
};
static SimpleShell::AutoTable k_reg(k_cmds);
