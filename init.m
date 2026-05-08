% Скрипт для парсинга логов из файла log_can.json
% Результат: logdata_matrix (N x 14 double)
inputFile = 'log_can.json';
if exist(inputFile, 'file')
    fullInputPath = which(inputFile);
    [inputPath, ~, ~] = fileparts(fullInputPath);
else
    error('Файл %s не найден.', inputFile);
end
outputFile = fullfile(inputPath, 'logdata.mat');

fid = fopen(inputFile, 'r');
if fid == -1
    error('Не удалось открыть %s', inputFile);
end

logdata = {};  % для отладки
lineNum = 0;
rows = {};

while ~feof(fid)
    line = strtrim(fgetl(fid));
    if isempty(line); continue; end
    lineNum = lineNum + 1;
    
    try
        jsonData = jsondecode(line);
    catch ME
        warning('Строка %d: JSON ошибка: %s', lineNum, ME.message);
        continue;
    end
    
    motorFields = fieldnames(jsonData.ESK);
    if isempty(motorFields)
        warning('Строка %d: поле ESK пусто', lineNum);
        continue;
    end
    motorName = motorFields{1};
    
    % leg: 0 = L, 1 = R
    if contains(motorName, '_L_')
        leg = 0;
    elseif contains(motorName, '_R_')
        leg = 1;
    else
        leg = -1;
        warning('Строка %d: неизвестная сторона %s', lineNum, motorName);
    end
    
    innerStruct = jsonData.ESK.(motorName);
    innerFields = fieldnames(innerStruct);
    if ismember('STATE1', innerFields)
        recType = 0;   % Angle
        dataStruct = innerStruct.STATE1;
    elseif ismember('ACCEL', innerFields)
        recType = 1;   % Accel
        dataStruct = innerStruct.ACCEL;
    else
        warning('Строка %d: неизвестный тип записи', lineNum);
        continue;
    end
    
    if ~isfield(dataStruct, 't')
        warning('Строка %d: поле t отсутствует', lineNum);
        t = NaN;
    else
        t = dataStruct.t;
    end
    
    % Инициализация всех полей NaN
    leg_angle = NaN; leg_vel = NaN; leg_acc = NaN;
    t_imu = NaN;
    acc_x = NaN; acc_y = NaN; acc_z = NaN;
    gyro_x = NaN; gyro_y = NaN; gyro_z = NaN;
    
    if recType == 0  % Angle
        if isfield(dataStruct, 'leg_angle')
            leg_angle = dataStruct.leg_angle * pi / 32767;
        end
        if isfield(dataStruct, 'leg_speed')
            leg_vel = dataStruct.leg_speed;
        end
        if isfield(dataStruct, 'leg_accel')
            leg_acc = dataStruct.leg_accel;
        end
    else  % Accel
        if isfield(dataStruct, 't_imu')
            t_imu = dataStruct.t_imu;
        end
        if isfield(dataStruct, 'accel_x')
            acc_x = dataStruct.accel_x;
        end
        if isfield(dataStruct, 'accel_y')
            acc_y = dataStruct.accel_y;
        end
        if isfield(dataStruct, 'accel_z')
            acc_z = dataStruct.accel_z;
        end
        if isfield(dataStruct, 'gyro_x')
            gyro_x = dataStruct.gyro_x;
        end
        if isfield(dataStruct, 'gyro_y')
            gyro_y = dataStruct.gyro_y;
        end
        if isfield(dataStruct, 'gyro_z')
            gyro_z = dataStruct.gyro_z;
        end
    end
    
    target = NaN;  % нет в данных, зарезервировано
    
    row = [t, leg, recType, target, leg_angle, leg_vel, leg_acc, t_imu, ...
           acc_x, acc_y, acc_z, gyro_x, gyro_y, gyro_z];
    
    rows{end+1} = row;
    logdata(end+1, :) = {t, leg, recType, dataStruct};
end
fclose(fid);

if isempty(rows)
    error('Не найдено ни одной валидной записи.');
end

logdata_matrix = cell2mat(rows');
fprintf('Сохранено %d записей, размер %d x %d\n', size(logdata_matrix,1), size(logdata_matrix,2));

if exist(outputFile, 'file')
    try delete(outputFile); catch; end
end
save(outputFile, 'logdata_matrix', 'logdata');




torque = readmatrix('TORQUE.xlsx');
torque_arg = torque(1:end, 1);
torque_value = torque(1:end, 2);
% Добавляем точки ДО начала и ПОСЛЕ конца для периодичности
phase_extended = [torque_arg(end-1) - 2*pi; torque_arg(end) - 2*pi; torque_arg; torque_arg(1) + 2*pi; torque_arg(2) + 2*pi; torque_arg(3) + 2*pi];
torque_extended = [torque_value(end-1); torque_value(end); torque_value; torque_value(1); torque_value(2); torque_value(3)];

% Сохраняем в MAT-файл для использования в Simulink
outputFile = fullfile(inputPath, 'torque_data.mat');
save(outputFile, 'phase_extended', 'torque_extended');

clearvars -except logdata_matrix logdata torque_value
