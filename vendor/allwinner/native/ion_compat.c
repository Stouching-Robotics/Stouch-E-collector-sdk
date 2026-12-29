/* SPDX-License-Identifier: MIT */
#include <fcntl.h>
#include <unistd.h>
/* Allocations/mappings are owned by libMemAdapter and cedar_heap. */
int CdcIonGetMemType(void) { return 1; }
int CdcIonOpen(void) { return open("/dev/cedar_dev", O_RDWR | O_CLOEXEC); }
int CdcIonClose(int fd) { return close(fd); }
