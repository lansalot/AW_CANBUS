#pragma once

#include <Arduino.h>

const char web_page_html[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>DiagStream</title>
<style>
* { margin: 0; padding: 0; box-sizing: border-box; }
body {
    font-family: 'Segoe UI', Tahoma, Geneva, Verdana, sans-serif;
    background: #111;
    color: #ddd;
    padding: 16px;
    display: flex;
    flex-direction: column;
    height: 100vh;
}
header {
    display: flex;
    justify-content: space-between;
    align-items: center;
    margin-bottom: 16px;
    padding-bottom: 8px;
    border-bottom: 1px solid #333;
}
h1 { font-size: 20px; color: #4a9eff; }
#conn-status {
    padding: 4px 12px;
    border-radius: 12px;
    font-size: 12px;
    background: #333;
}
#conn-status.connected { background: #1a4d1a; color: #4ade80; }
#conn-status.disconnected { background: #4d1a1a; color: #f87171; }
.container {
    display: flex;
    gap: 16px;
    flex: 1;
    overflow: hidden;
}
.panel {
    background: #1a1a1a;
    border: 1px solid #333;
    border-radius: 6px;
    display: flex;
    flex-direction: column;
    overflow: hidden;
}
.panel-header {
    padding: 10px 14px;
    background: #222;
    border-bottom: 1px solid #333;
    font-weight: 600;
    font-size: 13px;
    color: #888;
    text-transform: uppercase;
    letter-spacing: 0.5px;
    display: flex;
    justify-content: space-between;
    align-items: center;
    gap: 8px;
}
.toolbar { display: flex; gap: 6px; }
.toolbar button {
    background: #333;
    color: #ddd;
    border: 1px solid #444;
    border-radius: 3px;
    padding: 4px 10px;
    font-size: 11px;
    cursor: pointer;
    text-transform: none;
    letter-spacing: 0;
    font-weight: 500;
}
.toolbar button:hover { background: #444; }
.toolbar button.paused {
    background: #6b3410;
    color: #fbbf24;
    border-color: #8a4a1a;
}
.toolbar .filter-wrap {
    position: relative;
    display: flex;
    align-items: center;
}
.toolbar input[type="text"] {
    background: #0a0a0a;
    color: #ddd;
    border: 1px solid #444;
    border-radius: 3px;
    padding: 4px 22px 4px 8px;
    font-size: 11px;
    font-family: 'Courier New', monospace;
    width: 140px;
    outline: none;
    letter-spacing: 0;
    text-transform: none;
    font-weight: 400;
}
.toolbar input[type="text"]:focus {
    border-color: #4a9eff;
}
.toolbar input[type="text"]::placeholder {
    color: #666;
    text-transform: none;
    letter-spacing: 0;
    font-weight: 400;
}
.toolbar .filter-clear {
    position: absolute;
    right: 4px;
    background: transparent;
    border: none;
    color: #666;
    font-size: 14px;
    cursor: pointer;
    padding: 0 4px;
    line-height: 1;
    display: none;
}
.toolbar .filter-clear:hover { color: #ddd; background: transparent; }
.toolbar .filter-wrap.active input[type="text"] {
    border-color: #fbbf24;
}
#status-panel {
    flex: 0 0 320px;
    max-width: 400px;
}
#stream-panel { flex: 1; }
#status-grid {
    padding: 12px;
    overflow-y: auto;
    flex: 1;
}
.status-card {
    background: #222;
    border: 1px solid #333;
    border-radius: 4px;
    padding: 10px 12px;
    margin-bottom: 8px;
}
.status-class {
    font-size: 11px;
    color: #888;
    text-transform: uppercase;
    margin-bottom: 4px;
    letter-spacing: 0.5px;
}
.status-value {
    font-size: 15px;
    color: #4a9eff;
    font-weight: 500;
    word-break: break-word;
}
#stream-box {
    flex: 1;
    overflow-y: auto;
    padding: 12px;
    font-family: 'Courier New', monospace;
    font-size: 12px;
    line-height: 1.5;
    background: #0a0a0a;
}
.stream-line {
    margin-bottom: 4px;
    word-break: break-word;
}
.stream-time {
    color: #666;
    margin-right: 8px;
}
.stream-class {
    color: #fbbf24;
    margin-right: 8px;
}
.stream-msg { color: #ddd; }
@media (max-width: 768px) {
    .container { flex-direction: column; }
    #status-panel { flex: 0 0 auto; max-width: 100%; }
}
</style>
</head>
<body>
<header>
    <h1>DiagStream</h1>
    <div id="conn-status" class="disconnected">Disconnected</div>
</header>
<div class="container">
    <div class="panel" id="status-panel">
        <div class="panel-header">Status</div>
        <div id="status-grid"></div>
    </div>
    <div class="panel" id="stream-panel">
        <div class="panel-header">
            <span>Stream</span>
            <div class="toolbar">
                <div class="filter-wrap">
                    <input type="text" id="filter-input" placeholder="Filter...">
                    <button class="filter-clear" onclick="clearFilter()">&times;</button>
                </div>
                <button id="pause-btn" onclick="togglePause()">Pause</button>
                <button id="clear-btn" onclick="clearStream()">Clear</button>
            </div>
        </div>
        <div id="stream-box"></div>
    </div>
</div>
<script>
const statusGrid = document.getElementById('status-grid');
const streamBox = document.getElementById('stream-box');
const connStatus = document.getElementById('conn-status');
const pauseBtn = document.getElementById('pause-btn');
const filterInput = document.getElementById('filter-input');
const filterClear = document.querySelector('.filter-clear');
const filterWrap = document.querySelector('.filter-wrap');
const statusCards = {};
let evtSource;
let reconnectDelay = 1000;
let paused = false;
let missedCount = 0;
let filterText = '';

filterInput.addEventListener('input', (e) => {
    filterText = e.target.value.toLowerCase();
    if (filterText) {
        filterClear.style.display = 'block';
        filterWrap.classList.add('active');
    } else {
        filterClear.style.display = 'none';
        filterWrap.classList.remove('active');
    }
});

function connect() {
    evtSource = new EventSource('/sse');
    
    evtSource.onopen = () => {
        connStatus.textContent = 'Connected';
        connStatus.className = 'connected';
        reconnectDelay = 1000;
    };
    
    evtSource.onerror = () => {
        connStatus.textContent = 'Disconnected';
        connStatus.className = 'disconnected';
        evtSource.close();
        setTimeout(connect, reconnectDelay);
        reconnectDelay = Math.min(reconnectDelay * 2, 10000);
    };
    
    evtSource.onmessage = (evt) => {
        const msg = evt.data;
        const parts = msg.split(':');
        if (parts.length < 3) return;
        
        const type = parts[0];
        const cls = parts[1];
        const value = parts.slice(2).join(':');
        
        if (type === 'status') {
            updateStatus(cls, value);
        } else if (type === 'stream') {
            appendStream(cls, value);
        }
    };
}

function updateStatus(cls, value) {
    if (!statusCards[cls]) {
        const card = document.createElement('div');
        card.className = 'status-card';
        card.innerHTML = '<div class="status-class">' + escapeHtml(cls) + '</div>' +
                         '<div class="status-value"></div>';
        statusGrid.appendChild(card);
        statusCards[cls] = card.querySelector('.status-value');
    }
    statusCards[cls].textContent = value;
}

function appendStream(cls, msg) {
    if (paused) {
        missedCount++;
        pauseBtn.textContent = 'Resume (' + missedCount + ')';
        return;
    }
    if (filterText) {
        const haystack = (cls + ' ' + msg).toLowerCase();
        if (!haystack.includes(filterText)) return;
    }
    const line = document.createElement('div');
    line.className = 'stream-line';
    const time = new Date().toLocaleTimeString('en-US', { hour12: false });
    line.innerHTML = '<span class="stream-time">' + time + '</span>' +
                     '<span class="stream-class">[' + escapeHtml(cls) + ']</span>' +
                     '<span class="stream-msg">' + escapeHtml(msg) + '</span>';
    streamBox.appendChild(line);
    
    // Keep last 500 lines
    while (streamBox.children.length > 500) {
        streamBox.removeChild(streamBox.firstChild);
    }
    
    streamBox.scrollTop = streamBox.scrollHeight;
}

function togglePause() {
    paused = !paused;
    if (paused) {
        missedCount = 0;
        pauseBtn.textContent = 'Resume';
        pauseBtn.classList.add('paused');
    } else {
        pauseBtn.textContent = 'Pause';
        pauseBtn.classList.remove('paused');
    }
}

function clearStream() {
    streamBox.innerHTML = '';
    missedCount = 0;
    if (paused) pauseBtn.textContent = 'Resume';
}

function clearFilter() {
    filterInput.value = '';
    filterText = '';
    filterClear.style.display = 'none';
    filterWrap.classList.remove('active');
    filterInput.focus();
}

function escapeHtml(str) {
    const div = document.createElement('div');
    div.textContent = str;
    return div.innerHTML;
}

connect();
</script>
</body>
</html>
)rawliteral";