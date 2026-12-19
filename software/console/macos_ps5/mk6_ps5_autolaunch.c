/*
 * Tiny zero-idle-RAM macOS LaunchAgent helper for Project MK-VI PS5 DualSense auto-launch.
 * Invoked by launchd ONLY when IOKit detects a Sony DualSense (054C:0CE6) or DualSense Edge (054C:0DF2).
 * Debounces repeated HID interface events, spawns launch_ps5_mode.sh, and exits immediately.
 */
#include <CoreFoundation/CoreFoundation.h>
#include <dispatch/dispatch.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include <xpc/xpc.h>

static const char *STAMP_FILE = "/tmp/mk6_ps5_last_launch";
static const long DEBOUNCE_SEC = 4;

static int should_launch(void) {
    struct stat st;
    time_t now = time(NULL);
    if (stat(STAMP_FILE, &st) == 0) {
        if ((long)(now - st.st_mtime) < DEBOUNCE_SEC) {
            return 0;
        }
    }
    FILE *f = fopen(STAMP_FILE, "w");
    if (f) {
        fprintf(f, "%ld\n", (long)now);
        fclose(f);
    }
    return 1;
}

static void trigger_script(const char *script_path) {
    if (!should_launch()) {
        return;
    }
    pid_t pid = fork();
    if (pid == 0) {
        setsid();
        execl("/bin/zsh", "zsh", script_path, (char *)NULL);
        _exit(127);
    }
}

int main(int argc, char *argv[]) {
    const char *script_path = (argc > 1) ? argv[1] : "";
    if (script_path[0] == '\0') {
        return 1;
    }

    xpc_set_event_stream_handler("com.apple.iokit.matching", dispatch_get_main_queue(), ^(xpc_object_t event) {
        if (event != NULL) {
            trigger_script(script_path);
        }
    });

    /* Wait briefly for launchd to deliver the matching event, then exit so idle RAM returns to 0 MB. */
    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(1.2 * NSEC_PER_SEC)), dispatch_get_main_queue(), ^{
        exit(0);
    });
    dispatch_main();
    return 0;
}
