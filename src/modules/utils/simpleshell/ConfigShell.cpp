#include "SimpleShell.h"
#include "ConfigTable.h"
#include "ConfigStore.h"
#include "libs/StreamOutput.h"
#include "libs/utils.h"

#include <cstdio>
#include <cstring>
#include <string>

using std::string;

static SimpleShell::RegisteredTable shell_table;

static const char *const config_path = SimpleShell::CONFIG_PATH;
static const char *const default_config_path = "/sd/config.default";

// MakeraStudio's config-get and config-set. MakeraStudio parses these replies verbatim.
static void config_get_cmd(void *, const char *, string parameters, StreamOutput *stream)
{
    string source = shift_parameter(parameters);
    string setting = shift_parameter(parameters);
    char buf[64];
    if (setting.empty()) {
        if (ConfigTable::get(source.c_str(), buf, sizeof(buf))
            || ConfigStore::get_raw(config_path, source.c_str(), buf, sizeof(buf))) {
            stream->printf("cached: %s is set to %s\r\n", source.c_str(), buf);
        } else {
            stream->printf("cached: %s is not in config\r\n", source.c_str());
        }
        return;
    }
    if (source != "sd") {
        stream->printf("%s source does not exist\r\n", source.c_str());
        return;
    }
    if (ConfigStore::get_raw(config_path, setting.c_str(), buf, sizeof(buf))) {
        stream->printf("sd: %s is set to %s\r\n", setting.c_str(), buf);
    } else {
        stream->printf("sd: %s is not in config\r\n", setting.c_str());
    }
}

// Any key is accepted: config.txt also holds MakeraStudio's own settings.
static void config_set_cmd(void *, const char *, string parameters, StreamOutput *stream)
{
    string source = shift_parameter(parameters);
    string setting = shift_parameter(parameters);
    string value = shift_parameter(parameters);
    if (source.empty() || setting.empty() || value.empty()) {
        stream->printf("Usage: config-set source setting value # where source is sd, "
                       "setting is the key and value is the new value\r\n");
        return;
    }
    if (source != "sd") {
        stream->printf("%s source does not exist\r\n", source.c_str());
        return;
    }
    if (!ConfigStore::set(config_path, setting.c_str(), value.c_str())) {
        stream->printf("sd: %s could not be written\r\n", setting.c_str());
        return;
    }
    stream->printf("sd: %s has been set to %s\r\n", setting.c_str(), value.c_str());
}

// Prints "key = value", adding " (default: x)" when the value differs from the default.
static void print_key(StreamOutput *stream, const char *name, const ConfigTable::Group *g,
    const ConfigTable::Key *k)
{
    char value[64], dflt[64];
    ConfigTable::format(g, k, value, sizeof(value));
    ConfigTable::format_default(g, k, dflt, sizeof(dflt));
    if (strcmp(value, dflt) != 0) {
        stream->printf("%s = %s (default: %s)\n", name, value, dflt);
    } else {
        stream->printf("%s = %s\n", name, value);
    }
}

static void list_key(const char *name, const ConfigTable::Group *g, const ConfigTable::Key *k,
    void *user)
{
    print_key((StreamOutput *)user, name, g, k);
}

static void config_get(const string &key, StreamOutput *stream)
{
    char buf[64];
    const ConfigTable::Group *g; const ConfigTable::Key *k;
    if (ConfigTable::find(key.c_str(), &g, &k)) {
        if (!ConfigTable::build(ConfigStore::source(config_path))) {
            stream->printf("error:out of memory\n");
            return;
        }
        print_key(stream, key.c_str(), g, k);
        ConfigTable::release();
    } else if (ConfigStore::get_raw(config_path, key.c_str(), buf, sizeof(buf))) {
        stream->printf("%s = %s\n", key.c_str(), buf);
    } else {
        stream->printf("%s is not in config\n", key.c_str());
    }
}

static void config_set(const string &key, const string &value, StreamOutput *stream)
{
    if (!ConfigStore::set(config_path, key.c_str(), value.c_str())) {
        stream->printf("%s could not be written\n", key.c_str());
        return;
    }
    config_get(key, stream);
}

static void config_reset(const string &key, StreamOutput *stream)
{
    char buf[64];
    bool in_file = ConfigStore::get_raw(config_path, key.c_str(), buf, sizeof(buf));
    if (in_file && !ConfigStore::unset(config_path, key.c_str())) {
        stream->printf("%s could not be removed\n", key.c_str());
        return;
    }
    const ConfigTable::Group *g; const ConfigTable::Key *k;
    if (ConfigTable::find(key.c_str(), &g, &k)) {
        config_get(key, stream);
    } else if (in_file) {
        stream->printf("%s removed from config.txt\n", key.c_str());
    } else {
        stream->printf("%s is not in config\n", key.c_str());
    }
}

// config list | get <key> | set <key> <value> | reset <key>
static void config_cmd(void *, const char *, string parameters, StreamOutput *stream)
{
    string sub = shift_parameter(parameters);
    string key = shift_parameter(parameters);
    string value = shift_parameter(parameters);
    if (sub == "get" && !key.empty()) {
        config_get(key, stream);
        return;
    }
    if (sub == "set" && !key.empty() && !value.empty()) {
        config_set(key, value, stream);
        return;
    }
    if (sub == "reset" && !key.empty()) {
        config_reset(key, stream);
        return;
    }
    if (sub != "list") {
        stream->printf("Usage: config list [prefix] | config get <key> | config set <key> <value> | "
                       "config reset <key>\r\n");
        return;
    }
    if (!ConfigTable::build(ConfigStore::source(config_path))) {
        stream->printf("error:out of memory\n");
        return;
    }
    ConfigTable::for_each(list_key, stream, key.c_str());
    ConfigTable::release();
    struct UnknownCtx { StreamOutput *stream; const char *prefix; size_t plen; }
        uctx{stream, key.c_str(), key.size()};
    ConfigStore::for_each_line(config_path, [](const char *name, const char *val, void *u) {
        UnknownCtx *c = static_cast<UnknownCtx *>(u);
        if (strncmp(name, c->prefix, c->plen) != 0) return;
        const ConfigTable::Group *g; const ConfigTable::Key *k;
        if (ConfigTable::find(name, &g, &k)) return;
        c->stream->printf("%s = %s\n", name, val);
    }, &uctx);
}

// output all configs
static void config_get_all_cmd(void *, const char *, string parameters, StreamOutput *stream)
{
    string filename = config_path;
    while (!parameters.empty()) {
        string s = shift_parameter(parameters);
        if (s != "-e" && !s.empty())
            filename = s;
    }

    if (!ConfigStore::for_each_line(filename.c_str(), [](const char *key, const char *val, void *u) {
            static_cast<StreamOutput *>(u)->printf("%s=%s\n", key, val);
        }, stream)) {
        stream->printf("Config file not found: %s\r\n", filename.c_str());
    }
}

static bool copy_file(const char *from, const char *to, StreamOutput *stream,
                      const char *src_err, const char *dst_err)
{
    FILE *src = fopen(from, "r");
    if (src == nullptr) {
        stream->printf("%s: %s\r\n", src_err, from);
        return false;
    }
    FILE *dst = fopen(to, "w");
    if (dst == nullptr) {
        fclose(src);
        stream->printf("%s: %s\r\n", dst_err, to);
        return false;
    }
    int c;
    while ((c = fgetc(src)) != EOF) {
        fputc(c, dst);
    }
    fclose(dst);
    fclose(src);
    return true;
}

// restore config from default
static void config_restore_cmd(void *, const char *, string, StreamOutput *stream)
{
    if (copy_file(default_config_path, config_path, stream,
                  "Default file not found", "Config file not found or created fail"))
        stream->printf("Settings restored complete.\n");
}

// save current config file to default
static void config_default_cmd(void *, const char *, string, StreamOutput *stream)
{
    if (copy_file(config_path, default_config_path, stream,
                  "Config file not found", "Default file not found or created fail"))
        stream->printf("Settings save as default complete.\n");
}

void register_config_shell()
{
    static const SimpleShell::Command k_cmds[] = {
        { "config-get",     config_get_cmd,     "config-get sd|cache setting - read a setting",          SimpleShell::QUERY  },
        { "config-set",     config_set_cmd,     "config-set sd|cache setting value - write a setting",   SimpleShell::ACTION },
        { "config",         config_cmd,         "config get|set key [value] - read or write a setting",  SimpleShell::ACTION },
        { "config-get-all", config_get_all_cmd, "config-get-all [sd|cache] - every setting",             SimpleShell::QUERY  },
        { "config-restore", config_restore_cmd, "config-restore - the config from config.default",       SimpleShell::ACTION },
        { "config-default", config_default_cmd, "config-default - save the config as config.default",    SimpleShell::ACTION },
        { nullptr, nullptr, nullptr, SimpleShell::ACTION },
    };
    SimpleShell::add_commands(shell_table, k_cmds, nullptr);
}
