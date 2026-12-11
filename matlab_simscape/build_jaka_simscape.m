clear; clc;
bdclose('all');

DH = [...
      0.00,    0.00,  126.40,    0.00;
      0.00,   90.00,    0.00,   90.00;
    360.00,    0.00,    0.00,  -90.00;
    303.50,    0.00, -120.96,   90.00;
      0.00,   90.00,  119.45,   90.00;
      0.00,  -90.00,  112.80,    0.00];

n = size(DH, 1);

thisFileDir = fileparts(mfilename('fullpath'));
stlDir = fullfile(thisFileDir, '..', 'STL Links');
stlFiles = { ...
    fullfile(stlDir, 'link1_Zu5_01.stl'), ...
    fullfile(stlDir, 'link2_Zu5_02.stl'), ...
    fullfile(stlDir, 'link3_Zu5_03.stl'), ...
    fullfile(stlDir, 'link4_Zu5_04.stl'), ...
    fullfile(stlDir, 'link5_Zu5_05.stl'), ...
    fullfile(stlDir, 'link6_Zu5_06.stl')};
baseStl = fullfile(stlDir, 'base_Zu5_00.stl');

Kr = cell(1, n); Kt = cell(1, n);
Kr{1} = [1 0 0; 0 0 -1; 0 1 0];   Kt{1} = [0 0 -6.3];
Kr{2} = [1 0 0; 0 1 0; 0 0 1];    Kt{2} = [430 -6.3 -144.1];
Kr{3} = [1 0 0; 0 1 0; 0 0 1];    Kt{3} = [438.5 -6.3 -0.5];
Kr{4} = [1 0 0; 0 0 -1; 0 1 0];   Kt{4} = [135 -6.3 6.96];
Kr{5} = [1 0 0; 0 0 -1; 0 1 0];   Kt{5} = [135 6.96 0.35];
Kr{6} = [1 0 0; 0 1 0; 0 0 1];    Kt{6} = [135 -0.35 1.16];

modelName = 'robotJAKA_sim';
if bdIsLoaded(modelName)
    close_system(modelName, 0);
end
new_system(modelName);
open_system(modelName);
set_param(modelName, 'Solver', 'ode23t');
set_param(modelName, 'StopTime', '10');

libWorld     = 'sm_lib/Frames and Transforms/World Frame';
libRigidTf   = 'sm_lib/Frames and Transforms/Rigid Transform';
libSolid     = 'sm_lib/Body Elements/File Solid';
libRevolute  = 'sm_lib/Joints/Revolute Joint';
libSolverCfg = 'nesl_utility/Solver Configuration';
libMechCfg   = 'sm_lib/Utilities/Mechanism Configuration';
libPSConv    = 'nesl_utility/Simulink-PS Converter';

worldBlk  = [modelName '/World Frame'];
solverBlk = [modelName '/Solver Configuration'];
mechBlk   = [modelName '/Mechanism Configuration'];
baseBlk   = [modelName '/Base'];

add_block(libWorld, worldBlk, 'Position', [120 200 170 240]);
add_block(libSolverCfg, solverBlk, 'Position', [30 30 70 60]);
add_block(libMechCfg, mechBlk, 'Position', [30 90 70 120]);
add_block(libSolid, baseBlk, 'Position', [120 280 180 340]);
setFileSolid(baseBlk, baseStl);

worldPort = connPort(worldBlk, 'R');
add_line(modelName, worldPort, connPort(solverBlk, 'R'), 'autorouting', 'on');
add_line(modelName, worldPort, connPort(mechBlk, 'R'), 'autorouting', 'on');
add_line(modelName, worldPort, connPort(baseBlk, 'L'), 'autorouting', 'on');

xStep   = 180;
xCursor = 220;
yMid    = 200;
prevHandle = worldPort;

for i = 1:n
    rtA  = sprintf('%s/RT_A_%d', modelName, i);
    rj   = sprintf('%s/Joint_%d', modelName, i);
    rtB  = sprintf('%s/RT_B_%d', modelName, i);
    voff = sprintf('%s/VisualOffset_%d', modelName, i);
    sol  = sprintf('%s/Link_%d', modelName, i);
    qIn  = sprintf('%s/theta%d_in', modelName, i);
    bias = sprintf('%s/theta%d_homeBias', modelName, i);
    d2r  = sprintf('%s/theta%d_deg2rad', modelName, i);
    conv = sprintf('%s/theta%d_PSconv', modelName, i);

    add_block(libRigidTf, rtA, 'Position', [xCursor yMid xCursor+60 yMid+40]);
    set_param(rtA, 'RotationMethod', 'StandardAxis', ...
        'RotationStandardAxis', '+X', ...
        'RotationAngle', num2str(DH(i, 2)), ...
        'RotationAngleUnits', 'deg', ...
        'TranslationMethod', 'StandardAxis', ...
        'TranslationStandardAxis', '+X', ...
        'TranslationStandardOffset', num2str(DH(i, 1)), ...
        'TranslationStandardOffsetUnits', 'mm');
    add_line(modelName, prevHandle, connPort(rtA, 'L'), 'autorouting', 'on');
    xCursor = xCursor + xStep;

    add_block(libRevolute, rj, 'Position', [xCursor yMid xCursor+60 yMid+40]);
    add_line(modelName, connPort(rtA, 'R'), connPort(rj, 'L'), 'autorouting', 'on');
    xCursor = xCursor + xStep;

    add_block(libRigidTf, rtB, 'Position', [xCursor yMid xCursor+60 yMid+40]);
    set_param(rtB, 'TranslationMethod', 'StandardAxis', ...
        'TranslationStandardAxis', '+Z', ...
        'TranslationStandardOffset', num2str(DH(i, 3)), ...
        'TranslationStandardOffsetUnits', 'mm');
    add_line(modelName, connPort(rj, 'R'), connPort(rtB, 'L'), 'autorouting', 'on');
    xCursor = xCursor + xStep;

    frameOut = connPort(rtB, 'R');

    add_block(libRigidTf, voff, 'Position', [xCursor yMid+60 xCursor+60 yMid+100]);
    set_param(voff, 'RotationMethod', 'RotationMatrix', ...
        'RotationMatrix', mat2str(Kr{i}), ...
        'TranslationMethod', 'Cartesian', ...
        'TranslationCartesianOffset', mat2str(Kt{i}), ...
        'TranslationCartesianOffsetUnits', 'mm');
    add_line(modelName, frameOut, connPort(voff, 'L'), 'autorouting', 'on');

    add_block(libSolid, sol, 'Position', [xCursor yMid+140 xCursor+60 yMid+220]);
    setFileSolid(sol, stlFiles{i});
    add_line(modelName, connPort(voff, 'R'), connPort(sol, 'L'), 'autorouting', 'on');

    xSig = xCursor - 2*xStep;
    add_block('simulink/Sources/Constant', qIn, ...
        'Position', [xSig yMid-150 xSig+40 yMid-130], 'Value', '0');
    add_block('simulink/Math Operations/Bias', bias, ...
        'Position', [xSig+70 yMid-150 xSig+110 yMid-130], 'Bias', num2str(DH(i, 4)));
    add_block('simulink/Math Operations/Gain', d2r, ...
        'Position', [xSig+140 yMid-150 xSig+180 yMid-130], 'Gain', 'pi/180');
    add_block(libPSConv, conv, ...
        'Position', [xSig+210 yMid-150 xSig+250 yMid-130], ...
        'Unit', 'rad', ...
        'FilteringAndDerivatives', 'filter', ...
        'SimscapeFilterOrder', '2');
    add_line(modelName, outPort(qIn), inPort(bias), 'autorouting', 'on');
    add_line(modelName, outPort(bias), inPort(d2r), 'autorouting', 'on');
    add_line(modelName, outPort(d2r), inPort(conv), 'autorouting', 'on');

    set_param(rj, 'TorqueActuationMode', 'ComputedTorque', ...
        'MotionActuationMode', 'InputMotion');
    add_line(modelName, connPort(conv, 'R'), freePort(rj), 'autorouting', 'on');

    prevHandle = frameOut;
    xCursor = xCursor + xStep + 40;
end

try
    Simulink.BlockDiagram.arrangeSystem(modelName);
catch
end
save_system(modelName);
fprintf('Model "%s" selesai dibangun. Klik Run.\n', modelName);

function h = connPort(blockPath, side)
    ph = get_param(blockPath, 'PortHandles');
    if strcmp(side, 'L')
        c = [ph.LConn, ph.RConn];
    else
        c = [ph.RConn, ph.LConn];
    end
    h = c(1);
end

function h = outPort(blockPath)
    ph = get_param(blockPath, 'PortHandles');
    h = ph.Outport(1);
end

function h = inPort(blockPath)
    ph = get_param(blockPath, 'PortHandles');
    h = ph.Inport(1);
end

function h = freePort(blockPath)
    ph = get_param(blockPath, 'PortHandles');
    c = [ph.LConn, ph.RConn];
    h = c(arrayfun(@(p) get_param(p, 'Line') == -1, c));
    h = h(1);
end

function setFileSolid(blockPath, stlPath)
    if ~isfile(stlPath)
        error('File STL tidak ditemukan: %s', stlPath);
    end
    set_param(blockPath, 'ExtGeomFileName', stlPath, ...
        'UnitType', 'Custom', ...
        'ExtGeomFileUnits', 'mm', ...
        'InertiaType', 'calculateFromGeometry', ...
        'BasedOnType', 'density', ...
        'Density', '2700', ...
        'DensityUnits', 'kg/m^3');
end
