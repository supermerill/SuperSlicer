/*
 * semver.c
 *
 * Copyright (c) 2015-2017 Tomas Aparicio
 * MIT licensed
 */

#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "semver.h"

#define SLICE_SIZE   50
#define DELIMITER    "."
#define PR_DELIMITER "-"
#define MT_DELIMITER "+"
#define NUMBERS      "0123456789"
#define ALPHA        "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ"
#define DELIMITERS   DELIMITER PR_DELIMITER MT_DELIMITER
#define VALID_CHARS  NUMBERS ALPHA DELIMITERS

/*
 * This library parses and compares versions for C callers. Each parsed
 * version owns its counters and suffixes. Parsing builds a temporary result
 * so a failed call cannot damage a live version.
 *
 *   semver_parse validates the input, copies it to a local 256-byte buffer,
 *     and parses into a temporary version.
 *     semver_is_valid checks length and characters; failure returns -1 early.
 *     parse_slice splits '+' metadata first so its hyphens stay in metadata.
 *     parse_slice then splits '-' prerelease.
 *     semver_parse_version validates and allocates counters.
 *       read_counters parses two to four decimal groups.
 *     semver_free releases the temporary result on failure, or the caller's
 *       previous fields before moving the temporary result on success.
 *   semver_count_version calls read_counters directly without allocating.
 */
enum { MAX_SIZE = 255 };
static const int MAX_SAFE_INT = (unsigned int) -1 >> 1;

#ifdef _WIN32
  #define strdup _strdup
#endif

/**
 * Define comparison operators, storing the
 * ASCII code per each symbol in hexadecimal notation.
 */

enum operators {
  SYMBOL_GT = 0x3e,
  SYMBOL_LT = 0x3c,
  SYMBOL_EQ = 0x3d,
  SYMBOL_TF = 0x7e,
  SYMBOL_CF = 0x5e
};

/**
 * Private helpers
 */

/*
 * Remove [begin:len-begin] from str by moving len data from begin+len to begin.
 * If len is negative cut out to the end of the string.
 */
static int
strcut (char *str, int begin, int len) {
  size_t l;
  l = strlen(str);

  if((int)l < 0 || (int)l > MAX_SAFE_INT) return -1;

  if (len < 0) len = (int)l - begin + 1;
  if (begin + len > (int)l) len = (int)l - begin;
  memmove(str + begin, str + begin + len, l - len + 1 - begin);

  return len;
}

static int
contains (const char c, const char *matrix, size_t len) {
  size_t x;
  for (x = 0; x < len; x++)
    if ((char) matrix[x] == c) return 1;
  return 0;
}

static int
has_valid_chars (const char *str, const char *matrix) {
  size_t i, len, mlen;
  len = strlen(str);
  mlen = strlen(matrix);

  for (i = 0; i < len; i++)
    if (contains(str[i], matrix, mlen) == 0)
      return 0;

  return 1;
}

static int
binary_comparison (int x, int y) {
  if (x == y) return 0;
  if (x > y) return 1;
  return -1;
}

static int
parse_int (const char *s) {
  int valid, num;
  valid = has_valid_chars(s, NUMBERS);
  if (valid == 0) return -1;

  num = strtol(s, NULL, 10);
  if (num > MAX_SAFE_INT) return -1;

  return num;
}

/*
 * Split the caller's writable copy buf at the first sep. *out must be NULL
 * on entry. If sep is absent, leave buf and *out unchanged and return 0.
 * Reject an empty suffix, a leading, trailing or doubled dot, or any '+' in
 * the suffix; on error or allocation failure, leave buf and *out unchanged
 * and return -1. On success, replace sep in buf with NUL, store a malloc'ed
 * copy of the suffix in *out (caller frees with free) and return 0.
 */
static int
parse_slice (char *buf, char sep, char **out) {
  char *split = strchr(buf, sep);
  if (split == NULL) return 0;
  const char *suffix = split + 1;
  size_t len = strlen(suffix);
  if (!len || suffix[0] == '.' || suffix[len - 1] == '.' ||
      strstr(suffix, "..") || strchr(suffix, '+')) return -1;

  *out = malloc(len + 1);
  if (*out == NULL) return -1;
  memcpy(*out, suffix, len + 1);
  *split = '\0';
  return 0;
}

int
semver_parse (const char *str, semver_t *ver) {
  semver_t parsed = {0};
  char buf[MAX_SIZE + 1];
  if (!semver_is_valid(str)) return -1;
  strcpy(buf, str);
  if (parse_slice(buf, '+', &parsed.metadata) ||
      parse_slice(buf, '-', &parsed.prerelease) ||
      semver_parse_version(buf, &parsed)) {
    semver_free(&parsed);
    return -1;
  }
  semver_free(ver);
  *ver = parsed;
  return 0;
}

/* Read two to four dot-separated decimal groups (0..INT_MAX) into the
 * caller's four-element array and return the count. On error, return -1;
 * the caller must ignore any values already written. */
static int
read_counters(const char *str, int values[4]) {
  int count = 0;
  for (;;) {
    int value = 0;
    if (count == 4 || *str < '0' || *str > '9') return -1;
    do {
      int digit = *str++ - '0';
      /* Check before multiplying so an oversized group never overflows. */
      if (value > (INT_MAX - digit) / 10) return -1;
      value = value * 10 + digit;
    } while (*str >= '0' && *str <= '9');
    values[count++] = value;
    if (*str == '\0') return count >= 2 ? count : -1;
    if (*str++ != '.') return -1;
  }
}

int
semver_count_version(const char* str) {
  int values[4];
  return read_counters(str, values);
}

int
semver_parse_version (const char *str, semver_t *ver) {
  int values[4];
  int count = read_counters(str, values);
  if (count < 0) return -1;
  int *counters = malloc(count * sizeof(int));
  if (!counters) return -1;
  memcpy(counters, values, count * sizeof(int));
  free(ver->counters);
  ver->counters = counters;
  ver->counter_size = count;
  return 0;
}

static int
compare_prerelease (char *x, char *y) {
  char *lastx, *lasty, *xptr, *yptr, *endptr;
  size_t xlen, ylen, xn, yn, min;
  int xisnum, yisnum, xnum, ynum;
  int res;
  if (x == NULL && y == NULL) return 0;
  if (y == NULL && x) return -1;
  if (x == NULL && y) return 1;

  lastx = x;
  lasty = y;
  xlen = strlen(x);
  ylen = strlen(y);

  while (1) {
    if ((xptr = strchr(lastx, DELIMITER[0])) == NULL)
      xptr = x + xlen;
    if ((yptr = strchr(lasty, DELIMITER[0])) == NULL)
      yptr = y + ylen;

    xnum = strtol(lastx, &endptr, 10);
    xisnum = endptr == xptr ? 1 : 0;
    ynum = strtol(lasty, &endptr, 10);
    yisnum = endptr == yptr ? 1 : 0;

    if (xisnum && !yisnum) return -1;
    if (!xisnum && yisnum) return 1;

    if (xisnum && yisnum) {
      /* Numerical comparison */
      if (xnum != ynum) return xnum < ynum ? -1 : 1;
    } else {
      /* String comparison */
      xn = xptr - lastx;
      yn = yptr - lasty;
      min = xn < yn ? xn : yn;
      if ((res = strncmp(lastx, lasty, min))) return res < 0 ? -1 : 1;
      if (xn != yn) return xn < yn ? -1 : 1;
    }

    lastx = xptr + 1;
    lasty = yptr + 1;
    if (lastx == x + xlen + 1 && lasty == y + ylen + 1) break;
    if (lastx == x + xlen + 1) return -1;
    if (lasty == y + ylen + 1) return 1;
  }

  return 0;
}

int
semver_compare_prerelease (semver_t x, semver_t y) {
  return compare_prerelease(x.prerelease, y.prerelease);
}

/**
 * Performs a major, minor and patch binary comparison (x, y).
 * This function is mostly used internally
 *
 * Returns:
 *
 * `0` - If versiona are equal
 * `1` - If x is higher than y
 * `-1` - If x is lower than y
 */

int
semver_compare_version (semver_t x, semver_t y) {
  int res = binary_comparison(x.counter_size, y.counter_size);

  for (int i = 0; i < x.counter_size && i < y.counter_size; i++) {
      if ((res = binary_comparison(x.counters[i], y.counters[i])) != 0)
          return res;
  }

  return res;
}

/**
 * Compare two semantic versions (x, y).
 *
 * Returns:
 * - `1` if x is higher than y
 * - `0` if x is equal to y
 * - `-1` if x is lower than y
 */

int
semver_compare (semver_t x, semver_t y) {
  int res;

  if ((res = semver_compare_version(x, y)) == 0) {
    return semver_compare_prerelease(x, y);
  }

  return res;
}

/**
 * Performs a `greater than` comparison
 */

int
semver_gt (semver_t x, semver_t y) {
  return semver_compare(x, y) == 1;
}

/**
 * Performs a `lower than` comparison
 */

int
semver_lt (semver_t x, semver_t y) {
  return semver_compare(x, y) == -1;
}

/**
 * Performs a `equality` comparison
 */

int
semver_eq (semver_t x, semver_t y) {
  return semver_compare(x, y) == 0;
}

/**
 * Performs a `non equal to` comparison
 */

int
semver_neq (semver_t x, semver_t y) {
  return semver_compare(x, y) != 0;
}

/**
 * Performs a `greater than or equal` comparison
 */

int
semver_gte (semver_t x, semver_t y) {
  return semver_compare(x, y) >= 0;
}

/**
 * Performs a `lower than or equal` comparison
 */

int
semver_lte (semver_t x, semver_t y) {
  return semver_compare(x, y) <= 0;
}

/**
 * Checks if version `x` can be satisfied by `y`
 * performing a comparison with caret operator.
 *
 * See: https://docs.npmjs.com/misc/semver#caret-ranges-1-2-3-0-2-5-0-0-4
 *
 * Returns:
 *
 * `1` - Can be satisfied
 * `0` - Cannot be satisfied
 */

int
semver_satisfies_caret (semver_t x, semver_t y) {
  if (x.counter_size > 0 && y.counter_size > 0 && x.counters[0] == y.counters[0]) {
    if (x.counters[0] == 0) {
      return x.counter_size > 1 && y.counter_size > 1 && x.counters[1] >= y.counters[1];
    }
    return 1;
  }
  return 0;
}

/**
 * Checks if version `x` can be satisfied by `y`
 * performing a comparison with tilde operator.
 *
 * See: https://docs.npmjs.com/misc/semver#tilde-ranges-1-2-3-1-2-1
 *
 * Returns:
 *
 * `1` - Can be satisfied
 * `0` - Cannot be satisfied
 */

int
semver_satisfies_patch (semver_t x, semver_t y) {
  return x.counter_size > 1 && y.counter_size > 1 && x.counters[0] == y.counters[0]
      && x.counters[1] == y.counters[1];
}

/**
 * Checks if both versions can be satisfied
 * based on the given comparison operator.
 *
 * Allowed operators:
 *
 * - `=`  - Equality
 * - `>=` - Higher or equal to
 * - `<=` - Lower or equal to
 * - `<`  - Lower than
 * - `>`  - Higher than
 * - `^`  - Caret comparison (see https://docs.npmjs.com/misc/semver#caret-ranges-1-2-3-0-2-5-0-0-4)
 * - `~`  - Tilde comparison (see https://docs.npmjs.com/misc/semver#tilde-ranges-1-2-3-1-2-1)
 *
 * Returns:
 *
 * `1` - Can be satisfied
 * `0` - Cannot be satisfied
 */

int
semver_satisfies (semver_t x, semver_t y, const char *op) {
  int first, second;
  /* Extract the comparison operator */
  first = op[0];
  second = op[1];

  /* Caret operator */
  if (first == SYMBOL_CF)
    return semver_satisfies_caret(x, y);

  /* Tilde operator */
  if (first == SYMBOL_TF)
    return semver_satisfies_patch(x, y);

  /* Strict equality */
  if (first == SYMBOL_EQ)
    return semver_eq(x, y);

  /* Greater than or equal comparison */
  if (first == SYMBOL_GT) {
    if (second == SYMBOL_EQ) {
      return semver_gte(x, y);
    }
    return semver_gt(x, y);
  }

  /* Lower than or equal comparison */
  if (first == SYMBOL_LT) {
    if (second == SYMBOL_EQ) {
      return semver_lte(x, y);
    }
    return semver_lt(x, y);
  }

  return 0;
}

void
semver_free (semver_t *x) {
  if (x->metadata != NULL) {
    free(x->metadata);
    x->metadata = NULL;
  }
  if (x->prerelease != NULL) {
    free(x->prerelease);
    x->prerelease = NULL;
  }
  if (x->counters != NULL) {
      x->counter_size = 0;
      free(x->counters);
      x->counters = NULL;
  }
}

/**
 * Renders
 */

static void
concat_num (char * str, int x, char * sep) {
  char buf[SLICE_SIZE] = {0};
  if (sep == NULL) sprintf(buf, "%d", x);
  else sprintf(buf, "%s%d", sep, x);
  strcat(str, buf);
}

static void
concat_char (char * str, char * x, char * sep) {
  char buf[SLICE_SIZE] = {0};
  sprintf(buf, "%s%s", sep, x);
  strcat(str, buf);
}

/**
 * Render a given semver as string
 */

void
semver_render (semver_t *x, char *dest) {
  for (int i = 0; i < x->counter_size; ++i) {
      concat_num(dest, x->counters[i], i==0 ? NULL : DELIMITER);
  }
  if (x->prerelease) concat_char(dest, x->prerelease, PR_DELIMITER);
  if (x->metadata) concat_char(dest, x->metadata, MT_DELIMITER);
}

/**
 * Version bump helpers
 */

void
semver_bump_major (semver_t *x) {
  if(x->counter_size > 0)
    x->counters[0]++;
}

void
semver_bump_minor (semver_t *x) {
    if (x->counter_size > 1)
        x->counters[1]++;
}

void
semver_bump (semver_t *x, int idx) {
    if (x->counter_size > idx)
        x->counters[idx]++;
}

/**
 * Helpers
 */

static int
has_valid_length (const char *s) {
  return strlen(s) <= MAX_SIZE;
}

int
semver_is_valid (const char *s) {
  return has_valid_length(s)
      && has_valid_chars(s, VALID_CHARS);
}

/**
 * Removes non-valid characters in the given string.
 *
 * Returns:
 *
 * `0`  - Valid
 * `-1` - Invalid input
 */

int
semver_clean (char *s) {
  size_t i, len, mlen;
  int res;
  if (has_valid_length(s) == 0) return -1;

  len = strlen(s);
  mlen = strlen(VALID_CHARS);

  for (i = 0; i < len; i++) {
    if (contains(s[i], VALID_CHARS, mlen) == 0) {
      res = strcut(s, (int)i, 1);
      if(res == -1) return -1;
      --len; --i;
    }
  }

  return 0;
}

static int
char_to_int (const char * str) {
  int buf;
  size_t i,len, mlen;
  buf = 0;
  len = strlen(str);
  mlen = strlen(VALID_CHARS);

  for (i = 0; i < len; i++)
    if (contains(str[i], VALID_CHARS, mlen))
      buf += (int) str[i];

  return buf;
}

/**
 * Render a given semver as numeric value.
 * Useful for ordering and filtering.
 */

int
semver_numeric (semver_t *x) {
  int num;
  char buf[SLICE_SIZE * 3];
  memset(&buf, 0, SLICE_SIZE * 3);

  for (int i = 0; i < x->counter_size; ++i) {
      concat_num(buf, x->counters[i], NULL);
  }

  num = parse_int(buf);
  if(num == -1) return -1;

  if (x->prerelease) num += char_to_int(x->prerelease);
  if (x->metadata) num += char_to_int(x->metadata);

  return num;
}

char* semver_strdup(const char* src) {
    if (src == NULL) return NULL;
    size_t len = strlen(src) + 1;
    char* res = malloc(len);
    return res != NULL ? (char*)memcpy(res, src, len) : NULL;
}

int* semver_intdup(const int* src, int len) {
    if (src == NULL) return NULL;
    int* res = malloc(len * sizeof(int));
    return res != NULL ? (int*)memcpy(res, src, len * sizeof(int)) : NULL;
}

semver_t
semver_copy(const semver_t *ver) {
  semver_t res = *ver;
  if (ver->metadata != NULL) {
    res.metadata = semver_strdup(ver->metadata);
  }
  if (ver->prerelease != NULL) {
      res.prerelease = semver_strdup(ver->prerelease);
  }
  if (ver->counters != NULL) {
      res.counters = semver_intdup(ver->counters, ver->counter_size);
      if (res.counters == NULL)
          res.counter_size = 0;
  }
  return res;
}
