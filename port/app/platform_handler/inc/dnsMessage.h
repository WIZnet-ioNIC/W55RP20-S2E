/*
    dnsMessage.h

    The DNS query builder and reply parser of dnsHandler.c: a copy of ioLibrary_Driver v3.3.0 (86f8d55)
    Internet/DNS/dns.c dns_makequery() / parseDNSMSG(), which v3.3.0 made static. See dnsMessage.c.
*/

#ifndef _DNS_MESSAGE_H_
#define _DNS_MESSAGE_H_

#include <stdint.h>

#define DNSMSG_HDR_LEN      12      // Size of the fixed DNS header
#define DNSMSG_IGNORE       (-2)    // dnsmsg_parse_reply(): not the reply to the current query

/**
    @brief Make the query (QTYPE A, QCLASS IN, recursion desired) for the dotted host name.
    @param name Labels of 1 to 63 bytes, at most 253 characters, one trailing dot allowed
    @return The length of the message, or -1: the name is invalid or the query doesn't fit in buf
*/
int16_t dnsmsg_make_query(uint16_t id, const char * name, uint8_t * buf, uint16_t bufsize);

/**
    @brief Check that msg is the reply to the query with the ID qid for qname and take the IPv4 address of its answers.
    Nothing outside msg[0 .. msglen-1] is read.
    @return DNSMSG_IGNORE: not the reply to this query (too short, other ID, not a response, other opcode, not exactly one
            question or another question), 0: the server reports an error or no A record, 1: success, only then ip is written
*/
int8_t dnsmsg_parse_reply(const uint8_t * msg, uint16_t msglen, uint16_t qid, const char * qname, uint8_t * ip);

#endif /* _DNS_MESSAGE_H_ */
