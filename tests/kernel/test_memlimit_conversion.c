// SPDX-License-Identifier: BSD-2-Clause-Patent
// Device regression. Run as an ordinary user and as root on the same boot.
#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <unistd.h>

// XNU bsd/sys/kern_memorystatus.h, private to the platform SDK.
extern int memorystatus_control(uint32_t, int32_t, uint32_t, void *, size_t);
#define MEMORYSTATUS_CMD_CONVERT_MEMLIMIT_MB 28

static int convert(int32_t limit)
{
	return memorystatus_control(MEMORYSTATUS_CMD_CONVERT_MEMLIMIT_MB,
	    getpid(), (uint32_t)limit, NULL, 0);
}

int main(void)
{
	int value = convert(1);

	if (geteuid()) {
		if (value == -1 && errno == EPERM) {
			puts("unprivileged query denied");
			return 0;
		}
		return 1;
	}
	if (value < 0) {
		perror("convert positive limit");
		return 1;
	}
	int zero = convert(0);
	int negative = convert(-1);
	printf("1 -> %d, 0 -> %d, -1 -> %d MB\n", value, zero, negative);
	return value != 1 || zero <= 0 || zero != negative;
}
