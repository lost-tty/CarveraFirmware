#ifndef _VERSION__H
#define _VERSION__H

#define VERSION "2.1.0c"

class Version {
    public:
        const char *get_build(void) const;
        const char *get_build_date(void) const;
};

#endif
