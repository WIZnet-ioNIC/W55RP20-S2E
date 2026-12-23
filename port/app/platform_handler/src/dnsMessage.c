/*
    dnsMessage.c

    The DNS query builder and reply parser of dnsHandler.c.

    Copied from ioLibrary_Driver v3.3.0 (86f8d55) Internet/DNS/dns.c: dns_rd16(), dns_lower(), dns_walk_name(),
    dns_answer(), parseDNSMSG() and dns_makequery(). v3.3.0 made them static, and its DNS_run() blocks until the reply
    or the timeout, so dnsHandler.c keeps its own non-blocking state machine and uses this copy. Changes from the
    original: the names, the static put16() and the fixed opcode 0 (standard query) of dnsmsg_make_query().
*/

//! Copyright (c)  2013, WIZnet Co., LTD.
//! All rights reserved.
//!
//! Redistribution and use in source and binary forms, with or without
//! modification, are permitted provided that the following conditions
//! are met:
//!
//!     * Redistributions of source code must retain the above copyright
//! notice, this list of conditions and the following disclaimer.
//!     * Redistributions in binary form must reproduce the above copyright
//! notice, this list of conditions and the following disclaimer in the
//! documentation and/or other materials provided with the distribution.
//!     * Neither the name of the <ORGANIZATION> nor the names of its
//! contributors may be used to endorse or promote products derived
//! from this software without specific prior written permission.
//!
//! THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
//! AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
//! IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
//! ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
//! LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
//! CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
//! SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
//! INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
//! CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
//! ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
//! THE POSSIBILITY OF SUCH DAMAGE.

#include <string.h>

#include "dnsMessage.h"

#define DNSMSG_MAX_PTR_JUMPS    16      // Compression pointers followed at most while reading one name
#define DNSMSG_NAME_TEXT_MAX    253     // Longest host name without a trailing dot (255 octets on the wire)

#define DNSMSG_TYPE_A           1       // Host address
#define DNSMSG_CLASS_IN         1       // The ARPA Internet
#define DNSMSG_NO_ERROR         0

// Copies uint16_t to the network buffer with network byte order
static uint8_t * dnsmsg_put16(uint8_t * s, uint16_t i) {
    *s++ = (uint8_t)(i >> 8);
    *s++ = (uint8_t)i;
    return s;
}

static uint16_t dnsmsg_rd16(const uint8_t * p) {
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

// ASCII-only lower case, independent of the C locale
static char dnsmsg_lower(char c) {
    return (c >= 'A' && c <= 'Z') ? (char)(c - 'A' + 'a') : c;
}

/*
    Walks the (possibly compressed) domain name that starts at offset 'off' of a message of 'msglen' bytes. Nothing is
    read outside msg[0 .. msglen-1]. A compression pointer must point into the message body and before the previous
    jump target, so targets strictly decrease and a name cannot loop. At most DNSMSG_MAX_PTR_JUMPS pointers are
    followed and the name may be at most 255 octets long. If 'qname' is not NULL, '*match' is set to 1 when the name
    equals the dotted text 'qname' (ASCII case-insensitive, one trailing dot in 'qname' ignored) and to 0 otherwise.
    Returns the offset just past the name as stored at 'off' (after its zero label or its first pointer), or -1 if it
    is malformed.
*/
static int32_t dnsmsg_walk_name(const uint8_t * msg, uint16_t msglen, uint16_t off,
                                const char * qname, uint8_t * match) {
    uint32_t pos = off;
    uint32_t limit = msglen;    // The next pointer must point below this
    int32_t  next = -1;
    uint16_t wire = 0;          // Octets of the labels read so far
    uint8_t  jumps = 0;
    uint8_t  same = 1;
    uint16_t qi = 0;            // Position in qname

    for (;;) {
        uint8_t lab;

        if (pos >= msglen) {
            return -1;
        }
        lab = msg[pos];
        if ((lab & 0xC0) == 0xC0) {
            uint32_t ptr;
            if (pos + 1 >= msglen) {
                return -1;
            }
            ptr = ((uint32_t)(lab & 0x3F) << 8) | msg[pos + 1];
            if (next < 0) {
                next = (int32_t)(pos + 2);
            }
            if (ptr < DNSMSG_HDR_LEN || ptr >= pos || ptr >= limit || ++jumps > DNSMSG_MAX_PTR_JUMPS) {
                return -1;
            }
            limit = ptr;
            pos = ptr;
            continue;
        }
        if (lab & 0xC0) {
            return -1;          // Label types 0x40 and 0x80 are not defined
        }
        if (lab == 0) {
            if (next < 0) {
                next = (int32_t)(pos + 1);
            }
            break;
        }
        if (pos + 1 + lab > msglen) {
            return -1;
        }
        wire = (uint16_t)(wire + lab + 1);
        if (wire > 254) {       // 255 octets including the zero label
            return -1;
        }
        if (qname && same) {
            uint8_t k;
            for (k = 0; k < lab; k++) {
                char c = qname[qi + k];
                if (c == '\0' || c == '.' || dnsmsg_lower(c) != dnsmsg_lower((char)msg[pos + 1 + k])) {
                    same = 0;
                    break;
                }
            }
            if (same) {
                qi = (uint16_t)(qi + lab);
                if (qname[qi] == '.') {
                    qi++;
                } else if (qname[qi] != '\0') {
                    same = 0;
                }
            }
        }
        pos += 1u + lab;
    }
    if (qname) {
        *match = (uint8_t)(same && qname[qi] == '\0');
    }
    return next;
}

/*
    Parses the resource record at offset 'off' and moves past it by its RDLENGTH, whatever its type. An Internet-class
    A record with a 4-byte address is copied to 'ip' and flagged in '*found' (a later A record replaces an earlier one).
    Returns the offset of the next record, or -1 if the record does not fit in the message.
*/
static int32_t dnsmsg_answer(const uint8_t * msg, uint16_t msglen, uint16_t off,
                             uint8_t * ip, uint8_t * found) {
    int32_t  pos;
    uint16_t type, cls, rdlen;

    pos = dnsmsg_walk_name(msg, msglen, off, 0, 0);
    if (pos < 0 || (uint32_t)pos + 10 > msglen) {
        return -1;
    }
    type  = dnsmsg_rd16(&msg[pos]);
    cls   = dnsmsg_rd16(&msg[pos + 2]);
    rdlen = dnsmsg_rd16(&msg[pos + 8]);     // After type, class and TTL
    pos += 10;
    if ((uint32_t)pos + rdlen > msglen) {
        return -1;
    }
    if (type == DNSMSG_TYPE_A && cls == DNSMSG_CLASS_IN && rdlen == 4) {
        memcpy(ip, &msg[pos], 4);
        *found = 1;
    }
    return pos + rdlen;
}

int8_t dnsmsg_parse_reply(const uint8_t * msg, uint16_t msglen, uint16_t qid, const char * qname, uint8_t * ip) {
    uint16_t flags, ancount, i;
    int32_t  pos;
    uint8_t  match = 0, found = 0;
    uint8_t  addr[4];

    if (msglen < DNSMSG_HDR_LEN || dnsmsg_rd16(&msg[0]) != qid) {
        return DNSMSG_IGNORE;
    }
    flags = dnsmsg_rd16(&msg[2]);
    if ((flags & 0x8000) == 0 || ((flags >> 11) & 0x0F) != 0 || dnsmsg_rd16(&msg[4]) != 1) {
        return DNSMSG_IGNORE;
    }
    ancount = dnsmsg_rd16(&msg[6]);

    // Question: same name, type A, class IN
    pos = dnsmsg_walk_name(msg, msglen, DNSMSG_HDR_LEN, qname, &match);
    if (pos < 0 || !match || (uint32_t)pos + 4 > msglen ||
            dnsmsg_rd16(&msg[pos]) != DNSMSG_TYPE_A || dnsmsg_rd16(&msg[pos + 2]) != DNSMSG_CLASS_IN) {
        return DNSMSG_IGNORE;
    }
    pos += 4;

    if ((flags & 0x000F) != DNSMSG_NO_ERROR) {
        return 0;
    }

    // Answers: stop at the end of the data even if ancount claims more
    for (i = 0; i < ancount && (uint32_t)pos < msglen; i++) {
        pos = dnsmsg_answer(msg, msglen, (uint16_t)pos, addr, &found);
        if (pos < 0) {
            break;
        }
    }
    if (!found) {
        return 0;
    }
    memcpy(ip, addr, 4);
    return 1;
}

int16_t dnsmsg_make_query(uint16_t id, const char * name, uint8_t * buf, uint16_t bufsize) {
    uint16_t n, i, start, pos, len;

    for (n = 0; name[n] != '\0'; n++) {
        if (n > DNSMSG_NAME_TEXT_MAX) {
            return -1;
        }
    }
    if (n > 0 && name[n - 1] == '.') {
        n--;
    }
    if (n == 0 || n > DNSMSG_NAME_TEXT_MAX || (uint32_t)DNSMSG_HDR_LEN + n + 2 + 4 > bufsize) {
        return -1;
    }

    dnsmsg_put16(&buf[0], id);
    dnsmsg_put16(&buf[2], 0x0100);                      // Standard query, recursion desired
    dnsmsg_put16(&buf[4], 1);
    memset(&buf[6], 0, 6);

    pos = DNSMSG_HDR_LEN;
    start = 0;
    for (i = 0; i <= n; i++) {
        if (i == n || name[i] == '.') {
            len = (uint16_t)(i - start);
            if (len == 0 || len > 63) {
                return -1;
            }
            buf[pos++] = (uint8_t)len;
            memcpy(&buf[pos], &name[start], len);
            pos = (uint16_t)(pos + len);
            start = (uint16_t)(i + 1);
        }
    }
    buf[pos++] = 0;
    dnsmsg_put16(&buf[pos], DNSMSG_TYPE_A);             // Type
    dnsmsg_put16(&buf[pos + 2], DNSMSG_CLASS_IN);       // Class
    return (int16_t)(pos + 4);
}
