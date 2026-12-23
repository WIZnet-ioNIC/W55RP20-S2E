/**
    @file		httpd.c
    @brief 		functions associated http processing
*/

#include <ctype.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include "socket.h"
#include "httpParser.h"
#include "util.h"

#include "WIZ5XXSR-RP_Debug.h"

/*****************************************************************************
    Public types/enumerations/variables
 ****************************************************************************/
//uint8_t BUFPUB[2048];
//uint8_t BUFPUB[256];

/*****************************************************************************
    Private functions
 ****************************************************************************/
static void replacetochar(uint8_t * str, uint8_t oldchar, uint8_t newchar); 	/* Replace old character with new character in the string */
static uint8_t C2D(uint8_t c); 												/* Convert a character to HEX */

/**
    @brief	convert escape characters(%XX) to ASCII character
*/
void unescape_http_url(
    char * url	/**< pointer to be converted ( escape characters )*/
) {
    int x, y;

    for (x = 0, y = 0; url[y]; ++x, ++y) {
        // An incomplete escape sequence is not converted
        if (((url[x] = url[y]) == '%') && isxdigit((uint8_t)url[y + 1]) && isxdigit((uint8_t)url[y + 2])) {
            url[x] = C2D(url[y + 1]) * 0x10+C2D(url[y + 2]);
            y += 2;
        }
    }
    url[x] = '\0';
}


/**
    @brief	make response header such as html, gif, jpeg,etc.
*/
void make_http_response_head(
    char * buf, 	/**< pointer to response header to be made */
    char type, 	/**< response type */
    uint32_t len	/**< size of response header */
) {
    char * head;
    char tmp[10];

    /*  file type*/
    if	(type == PTYPE_HTML) {
        head = RES_HTMLHEAD_OK;
    } else if (type == PTYPE_GIF) {
        head = RES_GIFHEAD_OK;
    } else if (type == PTYPE_TEXT)	{
        head = RES_TEXTHEAD_OK;
    } else if (type == PTYPE_JPEG)	{
        head = RES_JPEGHEAD_OK;
    } else if (type == PTYPE_FLASH)	{
        head = RES_FLASHHEAD_OK;
    } else if (type == PTYPE_XML) {
        head =  RES_XMLHEAD_OK;
    } else if (type == PTYPE_CSS) {
        head = RES_CSSHEAD_OK;
    } else if (type == PTYPE_JSON)	{
        head = RES_JSONHEAD_OK;
    } else if (type == PTYPE_JS) {
        head = RES_JSHEAD_OK;
    } else if (type == PTYPE_CGI) {
        head = RES_CGIHEAD_OK;
    } else if (type == PTYPE_PNG) {
        head = RES_PNGHEAD_OK;
    } else if (type == PTYPE_ICO) {
        head = RES_ICOHEAD_OK;
    } else if (type == PTYPE_TTF) {
        head = RES_TTFHEAD_OK;
    } else if (type == PTYPE_OTF) {
        head = RES_OTFHEAD_OK;
    } else if (type == PTYPE_WOFF)	{
        head = RES_WOFFHEAD_OK;
    } else if (type == PTYPE_EOT) {
        head = RES_EOTHEAD_OK;
    } else if (type == PTYPE_SVG) {
        head = RES_SVGHEAD_OK;
    }
#ifdef _HTTPPARSER_DEBUG_
    else {
        head = NULL;
        printf("\r\n\r\n-MAKE HEAD UNKNOWN-\r\n");
    }
#else
    else {
        head = NULL;
    }
#endif

    sprintf(tmp, "%ld", len);
    strcpy(buf, head);
    strcat(buf, tmp);
    strcat(buf, "\r\n\r\n");
}


/**
    @brief	find MIME type of a file
*/
void find_http_uri_type(
    uint8_t * type, 	/**< type to be returned */
    uint8_t * buff		/**< file name */
) {
    /* Decide type according to extension*/

    char * buf;
    buf = (char *)buff;

    if	(strstr(buf, ".htm")	|| strstr(buf, ".html"))	{
        *type = PTYPE_HTML;
    } else if (strstr(buf, ".gif")) {
        *type = PTYPE_GIF;
    } else if (strstr(buf, ".text") 	|| strstr(buf, ".txt"))	{
        *type = PTYPE_TEXT;
    } else if (strstr(buf, ".jpeg") 	|| strstr(buf, ".jpg"))	{
        *type = PTYPE_JPEG;
    } else if (strstr(buf, ".swf")) {
        *type = PTYPE_FLASH;
    } else if (strstr(buf, ".cgi") 	|| strstr(buf, ".CGI"))	{
        *type = PTYPE_CGI;
    } else if (strstr(buf, ".json") 	|| strstr(buf, ".JSON"))	{
        *type = PTYPE_JSON;
    } else if (strstr(buf, ".js") 	|| strstr(buf, ".JS"))	{
        *type = PTYPE_JS;
    } else if (strstr(buf, ".CGI") 	|| strstr(buf, ".cgi"))	{
        *type = PTYPE_CGI;
    } else if (strstr(buf, ".xml") 	|| strstr(buf, ".XML"))	{
        *type = PTYPE_XML;
    } else if (strstr(buf, ".css") 	|| strstr(buf, ".CSS"))	{
        *type = PTYPE_CSS;
    } else if (strstr(buf, ".png") 	|| strstr(buf, ".PNG"))	{
        *type = PTYPE_PNG;
    } else if (strstr(buf, ".ico") 	|| strstr(buf, ".ICO"))	{
        *type = PTYPE_ICO;
    } else if (strstr(buf, ".ttf") 	|| strstr(buf, ".TTF"))	{
        *type = PTYPE_TTF;
    } else if (strstr(buf, ".otf") 	|| strstr(buf, ".OTF"))	{
        *type = PTYPE_OTF;
    } else if (strstr(buf, ".woff") 	|| strstr(buf, ".WOFF"))	{
        *type = PTYPE_WOFF;
    } else if (strstr(buf, ".eot") 	|| strstr(buf, ".EOT"))	{
        *type = PTYPE_EOT;
    } else if (strstr(buf, ".svg") 	|| strstr(buf, ".SVG"))	{
        *type = PTYPE_SVG;
    } else {
        *type = PTYPE_ERR;
    }
}


/**
    @brief	find the header field in the request header
    @return	number of the fields found, value is updated with the last one
*/
static uint8_t find_http_header(const uint8_t * buf, uint16_t header_len, const char * field, const uint8_t ** value) {
    uint8_t count = 0;
    uint16_t field_len = strlen(field);
    uint16_t i;

    // buf[header_len] is "\r\n\r\n", the comparison never exceeds the header
    for (i = 0; i + 2 + field_len <= header_len; i++) {
        if ((buf[i] == '\r') && (buf[i + 1] == '\n') && !strncasecmp((const char *)&buf[i + 2], field, field_len)) {
            *value = &buf[i + 2 + field_len];
            if (count < 0xFF) {
                count++;
            }
        }
    }
    return count;
}

/**
    @brief	parse the Content-Length field
    @return	0: success (has_content_len and content_len are updated), -1: invalid value
*/
static int parse_http_content_len(st_http_request * request, const uint8_t * buf) {
    const uint8_t * value = NULL;
    uint32_t len = 0;
    uint8_t digits = 0;
    uint8_t count;

    request->has_content_len = 0;
    request->content_len = 0;

    count = find_http_header(buf, request->header_len, "Content-Length:", &value);
    if (count == 0) {
        return 0;
    }
    if (count > 1) {
        return -1;
    }

    while ((*value == ' ') || (*value == '\t')) {
        value++;
    }
    while ((*value >= '0') && (*value <= '9')) {
        if (++digits > HTTP_CONTENT_LEN_DIGITS) {
            return -1;
        }
        len = len * 10 + (*value++ - '0');
    }
    while ((*value == ' ') || (*value == '\t')) {
        value++;
    }
    if ((digits == 0) || (*value != '\r')) {
        return -1;
    }

    request->has_content_len = 1;
    request->content_len = len;
    return 0;
}

/**
    @brief	check whether the whole request was received
    @return	HTTP_REQ_COMPLETE / HTTP_REQ_INCOMPLETE / HTTP_REQ_INVALID
*/
int check_http_request(
    const uint8_t * buf, 	/**< received data, buf[len] has to be a null terminator */
    uint16_t len,			/**< length of the received data */
    uint16_t buf_size		/**< size of the receive buffer, the null terminator is excluded */
) {
    st_http_request request;
    const char * header_end = strstr((const char *)buf, "\r\n\r\n");
    uint16_t body_len;

    if (header_end == NULL) {
        // A null character is not allowed in the header
        if (strlen((const char *)buf) < len) {
            return HTTP_REQ_INVALID;
        }
        return (len < buf_size) ? HTTP_REQ_INCOMPLETE : HTTP_REQ_INVALID;
    }

    if (strncasecmp((const char *)buf, "POST ", 5)) {
        return HTTP_REQ_COMPLETE;
    }

    request.header_len = (uint16_t)(header_end - (const char *)buf);
    if (parse_http_content_len(&request, buf) < 0) {
        return HTTP_REQ_INVALID;
    }

    body_len = len - request.header_len - 4;
    if (request.content_len <= body_len) {
        return HTTP_REQ_COMPLETE;
    }

    // The body larger than the buffer is the file upload: the part header is required, the rest is received by the CGI handler
    if (request.content_len > (uint32_t)(buf_size - request.header_len - 4)) {
        if ((len >= buf_size) || (strstr(header_end + 4, "\r\n\r\n") != NULL)) {
            return HTTP_REQ_COMPLETE;
        }
    }

    return HTTP_REQ_INCOMPLETE;
}

/**
    @brief	parse http request from a peer
*/
void parse_http_request(
    st_http_request * request, 	/**< request to be returned */
    uint8_t * buf,				/**< pointer to be parsed, buf[recv_len] has to be a null terminator */
    uint16_t recv_len,			/**< length of the received data */
    uint16_t request_size		/**< size of the request structure including the space behind the URI */
) {
    char *buf_ptr;
    uint8_t * uri;
    uint8_t * uri_buf;
    uint16_t uri_size = request_size - offsetof(st_http_request, URI);
    uint16_t uri_len;
    uint16_t body_len;

    // The result of the previous request must not be reused
    memset(request, 0x00, sizeof(st_http_request));
    request->METHOD = METHOD_ERR;
    request->recv_len = recv_len;

    buf_ptr = strstr((char *)buf, "\r\n\r\n");  //get header
    if (buf_ptr == NULL) {
        return;
    }
    request->header_len = (uint16_t)((uint8_t *)buf_ptr - buf);
    PRT_HTTP("header_len = %d\r\n", request->header_len);

    if (parse_http_content_len(request, buf) < 0) {
        return;
    }
    body_len = recv_len - request->header_len - 4;

    if (!strncmp((char *)buf, "GET ", 4) || !strncmp((char *)buf, "get ", 4) ||
            !strncmp((char *)buf, "HEAD ", 5) || !strncmp((char *)buf, "head ", 5)) {
        uri = (uint8_t *)strchr((char *)buf, ' ') + 1;
        while (*uri == ' ') {
            uri++;
        }
        uri_len = (uint16_t)strcspn((char *)uri, " ");
        // The request target has to be in the header and shorter than the URI buffer
        if ((uri_len == 0) || (uri_len >= MAX_URI_SIZE) || (uri + uri_len > buf + request->header_len)) {
            return;
        }
        memcpy(request->URI, uri, uri_len);
        request->URI[uri_len] = 0;
        request->METHOD = ((buf[0] == 'G') || (buf[0] == 'g')) ? METHOD_GET : METHOD_HEAD;
    } else if (!strncmp((char *)buf, "POST ", 5) || !strncmp((char *)buf, "post ", 5)) {
        uri = buf + 5;
        uri_len = recv_len - 5;
        request->uri_header_len = request->header_len - 5;

        if (request->content_len <= body_len) {
            // The whole body was received, it has to be stored in the URI buffer
            uri_len = request->uri_header_len + 4 + request->content_len;
            request->uri_body_len = request->content_len;
            if (uri_len >= uri_size) {
                return;
            }
        } else if (uri_len >= uri_size) {
            // File upload: only the header is used
            uri_len = uri_size - 1;
        }
        // The URI buffer of the POST request is extended to the end of request_size
        uri_buf = request->URI;
        memcpy(uri_buf, uri, uri_len);
        uri_buf[uri_len] = 0;
        request->METHOD = METHOD_POST;
    }
}

/**
    @brief	get next parameter value in the request
    @return	HTTP_PARAM_OK: param_buf is updated, HTTP_PARAM_NOT_FOUND, HTTP_PARAM_INVALID: the value doesn't fit param_buf
*/
int get_http_param_value(st_http_request * request, const char * param_name, char * param_buf, uint16_t param_size) {
    const uint8_t * body;
    const uint8_t * body_end;
    const uint8_t * end;
    uint16_t name_len;
    uint16_t len;

    if (!request || !param_name || !param_buf) {
        return HTTP_PARAM_INVALID;
    }

    name_len = strlen(param_name);
    body = request->URI + request->uri_header_len + 4;
    body_end = body + request->uri_body_len;

    // The name has to be at the start of the body or behind '&', and followed by '='
    while (body < body_end) {
        end = memchr(body, '&', body_end - body);
        if (end == NULL) {
            end = body_end;
        }

        if (((end - body) > name_len) && !memcmp(body, param_name, name_len) && (body[name_len] == '=')) {
            body += name_len + 1;
            len = end - body;
            if ((len >= param_size) || (memchr(body, 0, len) != NULL)) {
                return HTTP_PARAM_INVALID;
            }
            memcpy(param_buf, body, len);
            param_buf[len] = 0;
            replacetochar((uint8_t *)param_buf, '+', ' ');  // '+' of the escaped character is not a space
            unescape_http_url(param_buf);
#ifdef _HTTPPARSER_DEBUG_
            printf("  %s=%s\r\n", param_name, param_buf);
#endif
            return HTTP_PARAM_OK;
        }
        body = end + 1;
    }

    return HTTP_PARAM_NOT_FOUND;
}

/**
    @brief	get the requested URI name
    @return	0: success, -1: the name doesn't fit uri_buf (not changed)
*/
int get_http_uri_name(const uint8_t * uri, uint8_t * uri_buf, uint16_t uri_buf_size) {
    uint16_t len;

    if (!uri) {
        return -1;
    }

    len = (uint16_t)strcspn((const char *)uri, " ?");
    if (!((len == 1) && (uri[0] == '/')) && (len > 0)) {
        uri++;
        len--;
    }
    if (len >= uri_buf_size) {
        return -1;
    }
    memcpy(uri_buf, uri, len);
    uri_buf[len] = 0;

#ifdef _HTTPPARSER_DEBUG_
    printf("  uri_name = %s\r\n", uri_buf);
#endif

    return 0;
}

/**
    @brief	convert the dotted decimal string into the IP address
    @return	0: success, -1: invalid string (ip is not changed)
*/
int inet_addr_(uint8_t * addr, uint8_t *ip) {
    return is_ipaddr(addr, ip) ? 0 : -1;
}


/**
    @brief	CONVERT STRING INTO INTEGER
    @return	a integer number
*/
uint16_t ATOI(
    uint8_t * str,	/**< is a pointer to convert */
    uint8_t base	/**< is a base value (must be in the range 2 - 16) */
) {
    unsigned int num = 0;
    // debug_2013_11_25
    //        while (*str !=0)
    while ((*str != 0) && (*str != 0x20)) { // not include the space(0x020)
        num = num * base + C2D(*str++);
    }
    return num;
}

/**
    @brief Get the string between s1 and s2.
    @param src The information of URI
    @param s1 The start string to be researched
    @param s2 The end string to be researched
    @param sub The string between s1 and s2
    @param sub_size The size of sub including the null terminator
    @return The length of the string, -1: not found or the string doesn't fit (sub is not changed)
*/
int mid(const char* src, const char* s1, const char* s2, char* sub, uint16_t sub_size) {
    const char* sub1;
    const char* sub2;
    size_t n;

    sub1 = strstr(src, s1);
    if (sub1 == NULL) {
        return -1;
    }
    sub1 += strlen(s1);

    sub2 = strstr(sub1, s2);
    if (sub2 == NULL) {
        return -1;
    }

    n = (size_t)(sub2 - sub1);
    if (n >= sub_size) {
        return -1;
    }
    memcpy(sub, sub1, n);
    sub[n] = '\0';

    return (int)n;
}

////////////////////////////////////////////////////////////////////
// Static functions
////////////////////////////////////////////////////////////////////

/**
    @brief	replace the specified character in a string with new character
*/
static void replacetochar(
    uint8_t * str, 		/**< pointer to be replaced */
    uint8_t oldchar, 	/**< old character */
    uint8_t newchar	/**< new character */
) {
    int x;
    for (x = 0; str[x]; x++)
        if (str[x] == oldchar) {
            str[x] = newchar;
        }
}

/**
    @brief	CONVERT CHAR INTO HEX
    @return	HEX

    This function converts HEX(0-F) to a character
*/
static uint8_t C2D(
    uint8_t c	/**< is a character('0'-'F') to convert to HEX */
) {
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'a' && c <= 'f') {
        return 10 + c - 'a';
    }
    if (c >= 'A' && c <= 'F') {
        return 10 + c - 'A';
    }

    return (char)c;
}



