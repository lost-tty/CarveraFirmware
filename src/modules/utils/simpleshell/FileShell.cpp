#include "SimpleShell.h"
#include "FileTransfer.h"
#include "libs/Kernel.h"
#include "DirHandle.h"
#include "SDFAT.h"
#include "Program.h"
#include "PlayerTask.h"
#include "libs/StreamOutput.h"
#include "libs/Frame.h"
#include "libs/md5.h"
#include "libs/utils.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <string>

using std::string;

FileTransfer file_transfer;
extern SDFAT mounter;

static SimpleShell::RegisteredTable shell_table;

// a suspended job is not active but still reads on from its file
static bool being_played(const string &path, StreamOutput *stream)
{
    Program::Guard g;
    if (!program.playing() || path != program.job_name())
        return false;

    stream->printf("error:%s is being played\r\n", path.c_str());
    return true;
}

static void ls_cmd(void *, const char *, string parameters, StreamOutput *stream)
{
    string path, opts;
    while (!parameters.empty()) {
        string s = shift_parameter(parameters);
        if (s.empty()) break;
        if (s.front() == '-') {
            opts.append(s);
        } else {
            path = s;
            if (!parameters.empty()) {
                path.append(" ");
                path.append(parameters);
            }
            break;
        }
    }

    path = absolute_from_relative(path, stream);

    DIR *d = opendir(path.c_str());
    if (d == NULL) {
        stream->send(Frame::LOAD_ERROR, "Could not open directory!\r\n", 27);
        return;
    }

    struct dirent *p;
    struct tm timeinfo;
    char dirTmp[256];
    string chunk; // entries are sent in LOAD_INFO frames, split on entry boundaries

    while ((p = readdir(d)) != NULL) {
        if (p->d_name[0] == '.')
            continue;

        for (int i = 0; i < NAME_MAX; i++) {
            if (p->d_name[i] == ' ') p->d_name[i] = 0x01;
        }

        if (opts.find("-s", 0, 2) != string::npos) {
            get_fftime(p->d_date, p->d_time, &timeinfo);
            snprintf(dirTmp, sizeof(dirTmp), "%s%s %d %04d%02d%02d%02d%02d%02d\r\n",
                     string(p->d_name).c_str(), p->d_isdir ? "/" : "",
                     p->d_isdir ? 0 : p->d_fsize, timeinfo.tm_year + 1980, timeinfo.tm_mon, timeinfo.tm_mday,
                     timeinfo.tm_hour, timeinfo.tm_min, timeinfo.tm_sec);
        } else {
            snprintf(dirTmp, sizeof(dirTmp), "%s%s\r\n", string(p->d_name).c_str(), p->d_isdir ? "/" : "");
        }

        if (chunk.size() + strlen(dirTmp) > 480) {
            stream->send(Frame::LOAD_INFO, chunk.data(), chunk.size());
            chunk.clear();
        }
        chunk.append(dirTmp);
    }
    closedir(d);

    if (!chunk.empty())
        stream->send(Frame::LOAD_INFO, chunk.data(), chunk.size());
    stream->send(Frame::LOAD_FINISH, "Load directory finished.\r\n", 26);
}

static void remount_cmd(void *, const char *, string, StreamOutput *stream)
{
    mounter.remount();
    stream->printf("remounted\r\n");
}

static void rm_cmd(void *, const char *, string parameters, StreamOutput *stream)
{
    string path = absolute_from_relative(shift_parameter(parameters), stream);
    if (being_played(path, stream)) return;
    string md5_path = change_to_md5_path(path);
    string lz_path = change_to_lz_path(path);

    string toRemove = absolute_from_relative(path, stream);
    if (remove(toRemove.c_str()) != 0) {
        stream->printf("Could not delete %s \r\n", toRemove.c_str());
        stream->send(Frame::LOAD_ERROR, "ok\r\n", 4);
    } else {
        remove(absolute_from_relative(md5_path, stream).c_str());
        remove(absolute_from_relative(lz_path, stream).c_str());
        player_task.file_changed(toRemove.c_str());
        stream->send(Frame::LOAD_FINISH, "ok\r\n", 4);
    }
}

static void mv_cmd(void *, const char *, string parameters, StreamOutput *stream)
{
    string from = absolute_from_relative(shift_parameter(parameters), stream);
    string md5_from = change_to_md5_path(from);
    string lz_from = change_to_lz_path(from);
    string to = absolute_from_relative(shift_parameter(parameters), stream);
    if (being_played(from, stream) || being_played(to, stream)) return;
    string md5_to = change_to_md5_path(to);
    string lz_to = change_to_lz_path(to);

    if (rename(from.c_str(), to.c_str()) != 0) {
        stream->send(Frame::LOAD_ERROR, "ok\r\n", 4);
        stream->printf("Could not rename %s to %s\r\n", from.c_str(), to.c_str());
    } else {
        rename(md5_from.c_str(), md5_to.c_str());
        rename(lz_from.c_str(), lz_to.c_str());
        player_task.file_changed(from.c_str());
        player_task.file_changed(to.c_str());
        stream->send(Frame::LOAD_FINISH, "ok\r\n", 4);
        stream->printf("renamed %s to %s\r\n", from.c_str(), to.c_str());
    }
}

static void mkdir_cmd(void *, const char *, string parameters, StreamOutput *stream)
{
    string path = absolute_from_relative(shift_parameter(parameters), stream);
    string md5_path = change_to_md5_path(path);
    string lz_path = change_to_lz_path(path);

    if (mkdir(path.c_str(), 0) != 0) {
        stream->send(Frame::LOAD_ERROR, "ok\r\n", 4);
        stream->printf("could not create directory %s\r\n", path.c_str());
    } else {
        mkdir(md5_path.c_str(), 0);
        mkdir(lz_path.c_str(), 0);
        stream->send(Frame::LOAD_FINISH, "ok\r\n", 4);
        stream->printf("created directory %s\r\n", path.c_str());
    }
}

static void cd_cmd(void *, const char *, string parameters, StreamOutput *stream)
{
    string folder = absolute_from_relative(parameters, stream);
    DIR *d = opendir(folder.c_str());
    if (d == NULL) {
        stream->printf("Could not open directory %s \r\n", folder.c_str());
    } else {
        stream->set_cwd(folder);
        closedir(d);
    }
}

static void pwd_cmd(void *, const char *, string, StreamOutput *stream)
{
    stream->printf("%s\r\n", stream->cwd().c_str());
}

static void cat_cmd(void *, const char *, string parameters, StreamOutput *stream)
{
    string filename = absolute_from_relative(shift_parameter(parameters), stream);
    int limit = -1;
    int delay = 0;
    while (!parameters.empty()) {
        string s = shift_parameter(parameters);
        if (s == "-d") {
            string d = shift_parameter(parameters);
            char *e = NULL;
            delay = strtol(d.c_str(), &e, 10);
            if (e <= d.c_str()) delay = 0;
        } else if (!s.empty()) {
            char *e = NULL;
            limit = strtol(s.c_str(), &e, 10);
            if (e <= s.c_str()) limit = -1;
        }
    }

    if (delay > 0)
        delay_ms(delay * 1000);

    FILE *lp = fopen(filename.c_str(), "r");
    if (lp == NULL) {
        stream->printf("File not found: %s\r\n", filename.c_str());
        return;
    }

    char buffer[192];
    memset(buffer, 0, sizeof(buffer));
    int c;
    int newlines = 0;
    int charcnt = 0;

    while ((c = fgetc(lp)) != EOF) {
        buffer[charcnt++] = c;
        if (c == '\n') newlines++;
        if (charcnt > 190) {
            stream->send(Frame::INFO, buffer, charcnt);
            memset(buffer, 0, sizeof(buffer));
            charcnt = 0;
        }
        if (newlines == limit)
            break;
    }
    fclose(lp);

    if (charcnt > 0)
        stream->send(Frame::INFO, buffer, charcnt);
}

static void md5sum_cmd(void *, const char *, string parameters, StreamOutput *stream)
{
    string filename = absolute_from_relative(parameters, stream);
    FILE *lp = fopen(filename.c_str(), "r");
    if (lp == NULL) {
        stream->printf("File not found: %s\r\n", filename.c_str());
        return;
    }
    MD5 md5;
    int n;
    while ((n = file_transfer.hash_piece(lp, md5, &file_transfer)) > 0) {}

    if (n < 0)
        stream->printf("error: could not read %s\n", filename.c_str());
    else
        stream->printf("%s %s\n", md5.finalize().hexdigest().c_str(), filename.c_str());

    fclose(lp);
}

static void upload_cmd(void *, const char *, string parameters, StreamOutput *stream)
{
    string filename = absolute_from_relative(shift_parameter(parameters), stream);
    // a .lz upload replaces the file without the suffix
    if (being_played(FileTransfer::without_lz(filename), stream))
        return;

    file_transfer.begin(filename, stream, true);
}

static void download_cmd(void *, const char *, string parameters, StreamOutput *stream)
{
    string filename = absolute_from_relative(shift_parameter(parameters), stream);
    file_transfer.begin(filename, stream, false);
}

void register_file_shell()
{
    static const SimpleShell::Command k_cmds[] = {
        { "ls",       ls_cmd,       "ls [-s] [-e] [folder] - list directory contents",   SimpleShell::SHELL  },
        { "cd",       cd_cmd,       "cd folder - change directory",                      SimpleShell::ACTION },
        { "pwd",      pwd_cmd,      "pwd - print current working directory",             SimpleShell::QUERY  },
        { "cat",      cat_cmd,      "cat file [limit] [-e] [-d 10] - display file contents", SimpleShell::SHELL },
        { "rm",       rm_cmd,       "rm file [-e] - remove a file",                      SimpleShell::SHELL  },
        { "mv",       mv_cmd,       "mv file newfile [-e] - move/rename a file",         SimpleShell::ACTION },
        { "mkdir",    mkdir_cmd,    "mkdir directory - create a new directory",          SimpleShell::ACTION },
        { "upload",   upload_cmd,   "upload filename - save incoming text to a file",    SimpleShell::SHELL  },
        { "download", download_cmd, "download filename - download a file",               SimpleShell::SHELL  },
        { "remount",  remount_cmd,  "remount - remount the filesystem",                  SimpleShell::ACTION },
        { "md5sum",   md5sum_cmd,   "md5sum file - compute MD5 checksum",                SimpleShell::QUERY  },
        { nullptr, nullptr, nullptr, SimpleShell::ACTION },
    };
    SimpleShell::add_commands(shell_table, k_cmds, nullptr);

    static Kernel::Service io_svc;
    Kernel::add_io_service(io_svc, [](void *) { file_transfer.service(); }, nullptr);
}
