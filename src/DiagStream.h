#pragma once

#include <Arduino.h>
#include <NativeEthernet.h>

class DiagStream {
public:
    DiagStream();
    
    // Call after Ethernet.begin()
    void begin(uint16_t httpPort = 80);
    
    // Call every loop() iteration - handles HTTP and SSE
    void poll();
    
    // Log a message: "type:class:message"
    void log(const char* message);
    
    // Log with printf-style formatting
    void logf(const char* fmt, ...) __attribute__((format(printf, 2, 3)));
    
    // Number of connected SSE clients (0 or 1)
    size_t clientCount() const;
    
    // Get the local IP address
    IPAddress localIP() const;
    
private:
    static constexpr size_t MAX_STATUS_ENTRIES = 32;
    static constexpr size_t MAX_CLASS_NAME_LEN = 24;
    static constexpr size_t MAX_VALUE_LEN = 48;
    static constexpr size_t MAX_LOG_BUFFER = 256;
    
    struct StatusEntry {
        char className[MAX_CLASS_NAME_LEN];
        char value[MAX_VALUE_LEN];
        bool active;
    };
    
    EthernetServer server_;
    EthernetClient client_;
    uint16_t port_;
    bool started_;
    bool sseConnected_;
    
    StatusEntry statusTable_[MAX_STATUS_ENTRIES];
    char logBuffer_[MAX_LOG_BUFFER];
    
    // HTTP parsing
    bool parseHttpRequest(char* buffer, size_t len);
    void sendWebPage();
    void sendNotFound();
    void sendSSEHeaders();
    
    // SSE
    void sendSSEEvent(const char* message);
    
    // Status table management
    int findOrCreateStatus(const char* className);
    void updateStatus(int index, const char* value);
    void sendAllStatuses();
    
    // Helpers
    void parseMessage(const char* message);
};

// Optional global singleton
extern DiagStream diagStream;