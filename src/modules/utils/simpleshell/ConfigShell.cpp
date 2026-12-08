#include "SimpleShell.h"
#include "ConfigTable.h"
#include "libs/StreamOutput.h"
#include "libs/utils.h"

#include <cstdio>
#include <cstring>
#include <string>

using std::string;

static SimpleShell::RegisteredTable shell_table;

static const char *const config_path = SimpleShell::CONFIG_PATH;

// Skips the rest of a line longer than the read buffer, so its tail is not read as a line.
static void skip_long_line(FILE *fp, const char *line)
{
    size_t n = strlen(line);
    if (n == 0 || line[n - 1] == '\n') return;
    int c;
    while ((c = fgetc(fp)) != '\n' && c != EOF) { }
}

// Reads key's value from path, tokenized as the loader does. The last line wins.
static bool file_value(const char *path, const string &key, string &value)
{
    FILE *fp = fopen(path, "r");
    if (fp == nullptr) return false;
    char line[132];
    bool found = false;
    while (fgets(line, sizeof(line), fp) != nullptr) {
        skip_long_line(fp, line);
        size_t bk = strspn(line, " \t");
        if (line[bk] == '#') continue;
        size_t ek = bk + strcspn(line + bk, " \t\r\n");
        if (key.compare(0, string::npos, line + bk, ek - bk) != 0) continue;
        size_t bv = ek + strspn(line + ek, " \t");
        size_t ev = bv + strcspn(line + bv, " \t\r\n#");
        if (ev == bv) continue;
        value.assign(line + bv, ev - bv);
        found = true;
    }
    fclose(fp);
    return found;
}

// MakeraStudio's config-get and config-set. MakeraStudio parses these replies verbatim.
static void config_get_cmd(void *, const char *, string parameters, StreamOutput *stream)
{
    string source = shift_parameter(parameters);
    string setting = shift_parameter(parameters);
    if (setting.empty()) {
        char buf[64];
        string value;
        if (ConfigTable::get(source.c_str(), buf, sizeof(buf))) {
            stream->printf("cached: %s is set to %s\r\n", source.c_str(), buf);
        } else if (file_value(config_path, source, value)) {
            stream->printf("cached: %s is set to %s\r\n", source.c_str(), value.c_str());
        } else {
            stream->printf("cached: %s is not in config\r\n", source.c_str());
        }
        return;
    }
    if (source != "sd") {
        stream->printf("%s source does not exist\r\n", source.c_str());
        return;
    }
    string value;
    if (file_value(config_path, setting, value)) {
        stream->printf("sd: %s is set to %s\r\n", setting.c_str(), value.c_str());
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
    if (!ConfigTable::set(config_path, setting.c_str(), value.c_str())) {
        stream->printf("sd: %s could not be written\r\n", setting.c_str());
        return;
    }
    stream->printf("sd: %s has been set to %s\r\n", setting.c_str(), value.c_str());
}

// Calls fn(key, value) for each key line of path, tokenized as the loader does.
template<class Fn> static void each_file_line(const char *path, Fn fn)
{
    FILE *fp = fopen(path, "r");
    if (fp == nullptr) return;
    char line[132];
    while (fgets(line, sizeof(line), fp) != nullptr) {
        skip_long_line(fp, line);
        size_t bk = strspn(line, " \t");
        if (line[bk] == '#' || line[bk] == '\0') continue;
        size_t ek = bk + strcspn(line + bk, " \t\r\n");
        size_t bv = ek + strspn(line + ek, " \t");
        size_t ev = bv + strcspn(line + bv, " \t\r\n#");
        if (ek == bk || ev == bv) continue;
        line[ek] = '\0';
        line[ev] = '\0';
        fn(line + bk, line + bv);
    }
    fclose(fp);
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
    string value;
    const ConfigTable::Group *g; const ConfigTable::Key *k;
    if (ConfigTable::find(key.c_str(), &g, &k)) {
        if (!ConfigTable::build(config_path)) {
            stream->printf("error:out of memory\n");
            return;
        }
        print_key(stream, key.c_str(), g, k);
        ConfigTable::release();
    } else if (file_value(config_path, key, value)) {
        stream->printf("%s = %s\n", key.c_str(), value.c_str());
    } else {
        stream->printf("%s is not in config\n", key.c_str());
    }
}

static void config_set(const string &key, const string &value, StreamOutput *stream)
{
    if (!ConfigTable::set(config_path, key.c_str(), value.c_str())) {
        stream->printf("%s could not be written\n", key.c_str());
        return;
    }
    config_get(key, stream);
}

static void config_reset(const string &key, StreamOutput *stream)
{
    string value;
    bool in_file = file_value(config_path, key, value);
    if (in_file && !ConfigTable::unset(config_path, key.c_str())) {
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
    if (!ConfigTable::build(config_path)) {
        stream->printf("error:out of memory\n");
        return;
    }
    ConfigTable::for_each(list_key, stream, key.c_str());
    ConfigTable::release();
    each_file_line(config_path, [&](const char *name, const char *val) {
        if (strncmp(name, key.c_str(), key.size()) != 0) return;
        const ConfigTable::Group *g; const ConfigTable::Key *k;
        if (ConfigTable::find(name, &g, &k)) return;
        stream->printf("%s = %s\n", name, val);
    });
}

// output all configs
static void config_get_all_cmd(void *, const char *, string parameters, StreamOutput *stream)
{
    string filename = "/sd/config.txt";
    bool send_eof = false;
    while (!parameters.empty()) {
        string s = shift_parameter(parameters);
        if (s == "-e") {
            send_eof = true;
        } else if (!s.empty()) {
            filename = s;
        }
    }

    FILE *lp = fopen(filename.c_str(), "r");
    if (lp == NULL) {
        stream->printf("Config file not found: %s\r\n", filename.c_str());
        return;
    }
    string buffer;
    int c;
    while ((c = fgetc(lp)) != EOF) {
        buffer.append((char *)&c, 1);
        if (c == '\n') {
            if (buffer.length() < 3) {
                buffer.clear();
                continue;
            }
            size_t begin_key = buffer.find_first_not_of(" \t");
            if (begin_key == string::npos || buffer[begin_key] == '#') {
                buffer.clear();
                continue;
            }
            size_t end_key = buffer.find_first_of(" \t", begin_key);
            if (end_key == string::npos) {
                buffer.clear();
                continue;
            }
            size_t begin_value = buffer.find_first_not_of(" \t", end_key);
            if (begin_value == string::npos || buffer[begin_value] == '#') {
                buffer.clear();
                continue;
            }
            string key = buffer.substr(begin_key, end_key - begin_key);
            size_t end_value = buffer.find_first_of("\r\n# \t", begin_value + 1);
            size_t vsize = (end_value == string::npos) ? end_value : end_value - begin_value;
            string value = buffer.substr(begin_value, vsize);

            stream->printf("%s=%s\n", key.c_str(), value.c_str());
            buffer.clear();
        }
    }
    fclose(lp);
    (void)send_eof;
}

// restore config from default
static void config_restore_cmd(void *, const char *, string, StreamOutput *stream)
{
    const char *current_filename = "/sd/config.txt";
    const char *default_filename = "/sd/config.default";
    FILE *default_lp = fopen(default_filename, "r");
    if (default_lp == NULL) {
        stream->printf("Default file not found: %s\r\n", default_filename);
        return;
    }
    FILE *current_lp = fopen(current_filename, "w");
    if (current_lp == NULL) {
        fclose(default_lp);
        stream->printf("Config file not found or created fail: %s\r\n", current_filename);
        return;
    }

    int c;
    while ((c = fgetc(default_lp)) != EOF) {
        fputc(c, current_lp);
    }
    fclose(current_lp);
    fclose(default_lp);

    stream->printf("Settings restored complete.\n");
}

// save current config file to default
static void config_default_cmd(void *, const char *, string, StreamOutput *stream)
{
    const char *current_filename = "/sd/config.txt";
    const char *default_filename = "/sd/config.default";
    FILE *default_lp = fopen(default_filename, "w");
    if (default_lp == NULL) {
        stream->printf("Default file not found or created fail: %s\r\n", default_filename);
        return;
    }
    FILE *current_lp = fopen(current_filename, "r");
    if (current_lp == NULL) {
        fclose(default_lp);
        stream->printf("Config file not found: %s\r\n", current_filename);
        return;
    }

    int c;
    while ((c = fgetc(current_lp)) != EOF) {
        fputc(c, default_lp);
    }
    fclose(current_lp);
    fclose(default_lp);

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
