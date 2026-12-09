/* SPDX-License-Identifier: GPL-2.0-only */
/* Diagnostic build only (rw333d): where each -EBADMSG of a load came from. */
#ifndef _APPLE_SFTL_DIAG_H
#define _APPLE_SFTL_DIAG_H

int apple_sftl_diag_badmsg(const char *fn, int line);
void apple_sftl_diag_reset(void);
void apple_sftl_diag_dump(const char *stage, int ret);

#define SFTL_EBADMSG apple_sftl_diag_badmsg(__func__, __LINE__)

#endif
