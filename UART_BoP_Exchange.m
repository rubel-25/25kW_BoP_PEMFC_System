function cmd_signals = UART_BoP_Exchange(sensor_signals)
% Sends 15 sensor values to STM32, receives 16 command values back.
% sensor_signals: 15x1 double vector
% cmd_signals: 16x1 double vector

persistent uart_port;

% Initialize serial port once at simulation start
if isempty(uart_port)
    uart_port = serialport('COM6', 921600);
    % Change COM3 to your actual Nucleo COM port number
    configureTimeout(uart_port, 'off', 0);
    flush(uart_port, 'input');
    flush(uart_port, 'output');
end

% --- SEND: Pack 15 sensor floats into 62-byte packet ---
header_tx  = uint8(0xAA);
footer_tx  = uint8(0x55);
float_data = typecast(single(sensor_signals(:)), 'uint8'); % 15×4 = 60 bytes
tx_packet  = [header_tx; float_data(:); footer_tx];        % total 62 bytes

write(uart_port, tx_packet, 'uint8');

% --- RECEIVE: Wait for 66-byte command packet from STM32 ---
try
    rx_bytes = read(uart_port, 66, 'uint8');
    
    if rx_bytes(1) == uint8(0xBB) && rx_bytes(66) == uint8(0x55)
        payload      = rx_bytes(2:65);                      % 64 bytes = 16 floats
        cmd_signals  = double(typecast(payload, 'single')); % convert to double
    else
        % Header/footer mismatch — return zeros to protect plant
        cmd_signals = zeros(16, 1);
        flush(uart_port, 'input');                          % clear bad data
    end
catch
    % Timeout or read error — return zeros
    cmd_signals = zeros(16, 1);
end
end