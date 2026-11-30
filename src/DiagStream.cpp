#include "DiagStream.h"
#include "web_page.h"
#include <string.h>
#include <stdarg.h>

// Global singleton
DiagStream diagStream;

// ============================================================================
// DiagStream implementation - constructor, begin, poll
// ============================================================================
DiagStream::DiagStream()
    : server_(80),
      client_(),
      port_(80),
      started_(false),
      sseConnected_(false)
{
    memset(statusTable_, 0, sizeof(statusTable_));
    memset(logBuffer_, 0, sizeof(logBuffer_));
}

void DiagStream::begin(uint16_t httpPort) {
    port_ = httpPort;
    server_ = EthernetServer(port_);
    server_.begin();
    started_ = true;
    
    Serial.print("DiagStream: HTTP/SSE server on port ");
    Serial.println(port_);
    Serial.print("DiagStream: Open http://");
    Serial.print(Ethernet.localIP());
    Serial.print(":");
    Serial.println(port_);
}

void DiagStream::poll() {
    if (!started_) return;
    
    // If we have an active SSE connection, just check if it's still alive
    if (sseConnected_) {
        if (!client_.connected()) {
            sseConnected_ = false;
            client_.stop();
            client_ = EthernetClient(); // Reset for next connection
        }
        // SSE is server-to-client only, so we don't need to read anything
        return;
    }
    
    // Check for new client
    EthernetClient newClient = server_.available();
    if (!newClient) return;
    
    client_ = newClient;
    
    int avail = client_.available();
    if (avail <= 0) {
        // No request yet, but client connected - wait
        return;
    }
    
    char buffer[512];
    size_t len = (size_t)avail;
    if (len >= sizeof(buffer)) len = sizeof(buffer) - 1;
    len = client_.read((uint8_t*)buffer, len);
    buffer[len] = '\0';
    
    // HTTP request
    if (len >= 8 && strncmp(buffer, "GET /sse", 8) == 0) {
        // SSE stream
        sendSSEHeaders();
        sseConnected_ = true;
        sendAllStatuses();
    } else if (len >= 5 && strncmp(buffer, "GET /", 5) == 0) {
        sendWebPage();
        client_.stop();
        client_ = EthernetClient(); // Reset client object for next connection
    } else {
        sendNotFound();
        client_.stop();
        client_ = EthernetClient(); // Reset client object for next connection
    }
}

// ============================================================================
// HTTP responses
// ============================================================================
bool DiagStream::parseHttpRequest(char* buffer, size_t len) {
    return (len > 10 && strncmp(buffer, "GET ", 4) == 0);
}

void DiagStream::sendWebPage() {
    size_t pageLen = strlen_P(web_page_html);
    client_.print("HTTP/1.1 200 OK\r\n");
    client_.print("Content-Type: text/html; charset=utf-8\r\n");
    client_.print("Content-Length: ");
    client_.print(pageLen);
    client_.print("\r\n");
    client_.print("Connection: close\r\n");
    client_.print("\r\n");
    
    // Send in chunks from PROGMEM
    char chunk[256];
    size_t sent = 0;
    while (sent < pageLen) {
        size_t chunkLen = sizeof(chunk);
        if (sent + chunkLen > pageLen) chunkLen = pageLen - sent;
        memcpy_P(chunk, web_page_html + sent, chunkLen);
        client_.write((uint8_t*)chunk, chunkLen);
        sent += chunkLen;
    }
}

void DiagStream::sendNotFound() {
    const char* body = "404 Not Found";
    client_.print("HTTP/1.1 404 Not Found\r\n");
    client_.print("Content-Type: text/plain\r\n");
    client_.print("Content-Length: ");
    client_.print((int)strlen(body));
    client_.print("\r\n");
    client_.print("Connection: close\r\n\r\n");
    client_.print(body);
}


// ============================================================================
// SSE (Server-Sent Events) implementation
// ============================================================================
void DiagStream::sendSSEHeaders() {
    client_.print("HTTP/1.1 200 OK\r\n");
    client_.print("Content-Type: text/event-stream\r\n");
    client_.print("Cache-Control: no-cache\r\n");
    client_.print("Connection: keep-alive\r\n");
    client_.print("\r\n");
}

void DiagStream::sendSSEEvent(const char* message) {
    if (!sseConnected_) return;
    
    // Build the SSE frame: "data: message\n\n"
    size_t msgLen = strlen(message);
    size_t frameLen = 6 + msgLen + 2; // "data: " + message + "\n\n"
    
    char frame[512];
    if (frameLen >= sizeof(frame)) {
        // Message too long, truncate
        frameLen = sizeof(frame) - 1;
        msgLen = frameLen - 8;
    }
    
    memcpy(frame, "data: ", 6);
    memcpy(frame + 6, message, msgLen);
    frame[6 + msgLen] = '\n';
    frame[7 + msgLen] = '\n';
    frame[frameLen] = '\0';
    
    // Try to send - if it fails, the connection is dead
    size_t written = client_.write((uint8_t*)frame, frameLen);
    if (written != frameLen) {
        // Send failed - connection is dead
        sseConnected_ = false;
        client_.stop();
        client_ = EthernetClient(); // Reset for next connection
        return;
    }
}

// ============================================================================
// Status table management
// ============================================================================
int DiagStream::findOrCreateStatus(const char* className) {
    for (size_t i = 0; i < MAX_STATUS_ENTRIES; i++) {
        if (statusTable_[i].active && strcmp(statusTable_[i].className, className) == 0) {
            return i;
        }
    }
    for (size_t i = 0; i < MAX_STATUS_ENTRIES; i++) {
        if (!statusTable_[i].active) {
            statusTable_[i].active = true;
            strncpy(statusTable_[i].className, className, MAX_CLASS_NAME_LEN - 1);
            statusTable_[i].className[MAX_CLASS_NAME_LEN - 1] = '\0';
            statusTable_[i].value[0] = '\0';
            return i;
        }
    }
    return -1; // Table full
}

void DiagStream::updateStatus(int index, const char* value) {
    if (index < 0 || (size_t)index >= MAX_STATUS_ENTRIES) return;
    strncpy(statusTable_[index].value, value, MAX_VALUE_LEN - 1);
    statusTable_[index].value[MAX_VALUE_LEN - 1] = '\0';
}

void DiagStream::sendAllStatuses() {
    if (!sseConnected_) return;
    for (size_t i = 0; i < MAX_STATUS_ENTRIES; i++) {
        if (statusTable_[i].active) {
            char msg[128];
            snprintf(msg, sizeof(msg), "status:%s:%s",
                     statusTable_[i].className, statusTable_[i].value);
            sendSSEEvent(msg);
        }
    }
}

// ============================================================================
// Message parsing and logging
// ============================================================================
void DiagStream::parseMessage(const char* message) {
    const char* firstColon = strchr(message, ':');
    if (!firstColon) return;
    const char* secondColon = strchr(firstColon + 1, ':');
    if (!secondColon) return;
    
    size_t typeLen = firstColon - message;
    size_t classLen = secondColon - (firstColon + 1);
    
    char type[16];
    char className[MAX_CLASS_NAME_LEN];
    if (typeLen >= sizeof(type) || classLen >= sizeof(className)) return;
    
    memcpy(type, message, typeLen);
    type[typeLen] = '\0';
    memcpy(className, firstColon + 1, classLen);
    className[classLen] = '\0';
    
    const char* value = secondColon + 1;
    
    if (strcmp(type, "status") == 0) {
        int idx = findOrCreateStatus(className);
        if (idx >= 0) updateStatus(idx, value);
    }
}

void DiagStream::log(const char* message) {
    if (!started_) return;
    parseMessage(message);
    if (sseConnected_) {
        sendSSEEvent(message);
    }
}

void DiagStream::logf(const char* fmt, ...) {
    if (!started_) return;
    va_list args;
    va_start(args, fmt);
    vsnprintf(logBuffer_, sizeof(logBuffer_), fmt, args);
    va_end(args);
    log(logBuffer_);
}

size_t DiagStream::clientCount() const {
    return sseConnected_ ? 1 : 0;
}

IPAddress DiagStream::localIP() const {
    return Ethernet.localIP();
}