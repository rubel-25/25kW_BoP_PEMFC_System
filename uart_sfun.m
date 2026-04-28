function uart_sfun(block)
setup(block);

function setup(block)
block.NumInputPorts  = 1;
block.NumOutputPorts = 1;
block.InputPort(1).Dimensions        = 15;
block.InputPort(1).DatatypeID        = 0;    % 0 = double (matches Simscape native)
block.InputPort(1).DirectFeedthrough = true;
block.OutputPort(1).Dimensions       = 16;
block.OutputPort(1).DatatypeID       = 0;    % 0 = double (matches Simscape native)
block.SampleTimes = [0.01 0];
block.RegBlockMethod('Outputs',  @Outputs);
block.RegBlockMethod('Terminate',@Terminate);

function Outputs(block)
persistent uart_port;
if isempty(uart_port)
    uart_port = serialport('COM6', 921600);
    uart_port.Timeout = 1;
    flush(uart_port);
end

sensor_signals = block.InputPort(1).Data;  % double from Simscape plant
tx_bytes = uint8(zeros(60,1));
for i = 1:15
    b4 = typecast(single(sensor_signals(i)), 'uint8');  % cast to single for UART TX
    idx = int32((i-1)*4+1);
    tx_bytes(idx)   = b4(1);  tx_bytes(idx+1) = b4(2);
    tx_bytes(idx+2) = b4(3);  tx_bytes(idx+3) = b4(4);
end
write(uart_port, tx_bytes, 'uint8');

cmd = zeros(16,1);  % double output back to Simscape plant
try
    rx = read(uart_port, 64, 'uint8');
    for i = 1:16
        idx = int32((i-1)*4+1);
        b4 = uint8([rx(idx);rx(idx+1);rx(idx+2);rx(idx+3)]);
        cmd(i) = double(typecast(b4,'single'));  % cast from single UART RX to double
    end
catch
end
block.OutputPort(1).Data = cmd;

function Terminate(~)
persistent uart_port;
if ~isempty(uart_port)
    delete(uart_port);
    uart_port = [];
end
