/*
 * semver.h
 *
 * Copyright (c) 2015-2017 Tomas Aparicio
 * MIT licensed
 */

#ifndef __SEMVER_H
#define __SEMVER_H

#ifdef __cplusplus
extern "C" {
#endif

#ifndef SEMVER_VERSION
#define SEMVER_VERSION "0.2.0"
#endif

/**
 * Start with semver_t version = {0}, call semver_parse, compare valid versions
 * and call semver_free when done.
 *
 * Preconditions:
 * - String arguments must be non-NULL, NUL-terminated and unchanged during
 *   the call.
 * - Version pointers must be non-NULL.
 * - Output versions must be zero-initialized ({0}) or hold allocations owned
 *   by that version and compatible with free().
 *
 * Ownership and threads:
 * - Functions report errors via return codes and never throw.
 * - A parsed version owns counters (length counter_size), prerelease and
 *   metadata. An absent suffix is NULL.
 * - Do not share these allocations between independently freed versions.
 * - Modifying or freeing a version requires exclusive access to that version.
 */

typedef struct semver_version_s {
  int * counters;
  int counter_size;
  char * metadata;
  char * prerelease;
} semver_t;

/**
 * Set prototypes
 */

int
semver_satisfies (semver_t x, semver_t y, const char *op);

int
semver_satisfies_caret (semver_t x, semver_t y);

int
semver_satisfies_patch (semver_t x, semver_t y);

int
semver_compare (semver_t x, semver_t y);

int
semver_compare_version (semver_t x, semver_t y);

int
semver_compare_prerelease (semver_t x, semver_t y);

int
semver_gt (semver_t x, semver_t y);

int
semver_gte (semver_t x, semver_t y);

int
semver_lt (semver_t x, semver_t y);

int
semver_lte (semver_t x, semver_t y);

int
semver_eq (semver_t x, semver_t y);

int
semver_neq (semver_t x, semver_t y);

/* Parse at most 255 bytes: two to four dot-separated decimal numbers
 * (0..INT_MAX), an optional -prerelease and an optional +metadata.
 * Each suffix is a nonempty list of nonempty dot-separated parts made of
 * ASCII letters, digits and hyphens. Metadata is split off first, so a hyphen
 * after '+' stays in metadata and a second '+' is rejected.
 * On success, free all previous fields of *ver, store the new owned fields
 * and return 0. On invalid input or allocation failure, leave *ver unchanged
 * and return -1. */
int
semver_parse (const char *str, semver_t *ver);

/* Count two to four dot-separated decimal groups (0..INT_MAX) in a numeric
 * string with no suffix. Return the group count (2 to 4) or -1 on error.
 * Allocates nothing and modifies nothing. */
int
semver_count_version(const char* str);

/* Parse a numeric string using the same rules as semver_count_version.
 * On success, free the previous counters array, store the new counters and
 * counter_size, leave prerelease and metadata unchanged and return 0.
 * On invalid input or allocation failure, leave *ver unchanged and
 * return -1. */
int
semver_parse_version(const char* str, semver_t* ver);

void
semver_render (semver_t *x, char *dest);

int
semver_numeric (semver_t *x);

void
semver_bump_major (semver_t *x);

void
semver_bump_minor (semver_t *x);

void
semver_bump (semver_t *x, int idx);

/* Free counters, prerelease and metadata, set those pointers to NULL and set
 * counter_size to 0. Does not free x itself. Repeated calls are safe. */
void
semver_free (semver_t *x);

/* Return 1 for 0 to 255 ASCII letters, digits, dots, hyphens and plus signs
 * (including the empty string), otherwise 0. Does not modify the input or
 * check version syntax; use semver_parse for full validation. */
int
semver_is_valid (const char *s);

int
semver_clean (char *s);

char *
semver_strdup(const char *src);

semver_t
semver_copy(const semver_t *ver);

#ifdef __cplusplus
}
#endif

#endif
