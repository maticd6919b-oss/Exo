function sf_analizator(block)
% Level-2 MATLAB file S-Function for analizator
% Это S-функция уровня 2 для Simulink, реализующая блок-анализатор походки.

setup(block);

end

function setup(block)
% Регистрация количества портов
block.NumInputPorts  = 1;   % один входной порт
block.NumOutputPorts = 3;   % два выходных порта

% Настройка входного порта (11 сигналов)
block.InputPort(1).Dimensions        = 7;
block.InputPort(1).DatatypeID        = 0;           % double
block.InputPort(1).Complexity        = 'Real';
block.InputPort(1).DirectFeedthrough = true;

% Настройка выходных портов
block.OutputPort(1).Dimensions       = 3;           % угол_цикла, коэффициент, режим
block.OutputPort(1).DatatypeID       = 0;
block.OutputPort(1).Complexity       = 'Real';

block.OutputPort(2).Dimensions       = 6;           % триггеры фаз
block.OutputPort(2).DatatypeID       = 0;
block.OutputPort(2).Complexity       = 'Real';

block.OutputPort(3).Dimensions       = 1;           % выход момента
block.OutputPort(3).DatatypeID       = 0;
block.OutputPort(3).Complexity       = 'Real';

% Явно задаём режим дискретизации для выходных портов
for i = 1:3
    block.OutputPort(i).SamplingMode = 'Sample';
end

% Один диалоговый параметр
block.NumDialogPrms = 1;

% Шаг дискретизации
block.SampleTimes = [1e-3 0];

% Регистрация методов
block.RegBlockMethod('PostPropagationSetup',    @DoPostPropSetup);
block.RegBlockMethod('InitializeConditions', @InitializeConditions);
block.RegBlockMethod('Outputs', @Outputs);
block.RegBlockMethod('Update', @Update);
block.RegBlockMethod('Terminate', @Terminate);
block.RegBlockMethod('SetInputPortSamplingMode', @SetInputPortSamplingMode);   % <-- добавлено

end

function SetInputPortSamplingMode(block, idx, mode)
% Устанавливает режим дискретизации входного порта в соответствии
% с требованием, переданным в аргументе mode.
    block.InputPort(idx).SamplingMode = mode;
end

function DoPostPropSetup(block)
% Настройка Dwork (дискретных состояний) – выделяем память под внутренние переменные
block.NumDworks = 1;
block.Dwork(1).Name            = 'x';
block.Dwork(1).Dimensions      = 54;
block.Dwork(1).DatatypeID      = 0;
block.Dwork(1).Complexity      = 'Real';
block.Dwork(1).UsedAsDiscState = true;
end

function InitializeConditions(block)
% Задание начальных значений Dwork (все нули)
block.Dwork(1).Data = zeros(54, 1);
end

function Outputs(block)
    % Основная логика – выполняется на каждом шаге симуляции,
    % когда требуется рассчитать выходные сигналы.
    
    t = block.CurrentTime;               % текущее время симуляции
    u = block.InputPort(1).Data;         % вектор входа (9 элементов)
    
    % Извлекаем текущее состояние из Dwork
    dwork = block.Dwork(1).Data;
    phase_counter   = dwork(1);          % счётчик событий , показывает текущую фазу
    assist_gain  = dwork(2);             % модификатор помощи
    last_reset_time   = dwork(3);        % время последнего сброса или начала остановки
    stop_flag  = dwork(4);               % флаг режима останова (1 – произошёл сбой)
    step_period = dwork(5);              % замеренный период шагов (корректируется каждое событие)
    d_alpha = dwork(6);                  % разность угла ног - для детектирования скрещивания
    virtual_start_time = dwork(7);       % мнимое время окончания фазы
    overflow_flag = dwork(8);            % флаг переполнения - счетчик перешел через 1
    prev_time = dwork(9);               % время с предыдущего расчета
    omega_prev = dwork(10:11);           % угловая скорость с предыдущего шага
    current_torque = dwork(12:13);       % текущий момент
    hermite_coeffsR = dwork(14:17);      % Коэффициенты сплайна R
    hermite_coeffsL = dwork(18:21);      % Коэффициенты сплайна L
    T_phaseR = dwork(22:27);             % момент ноги R по событиям (6 значений)
    T_phaseL = dwork(28:33);             % момент ноги L по событиям (6 значений)
    phase_angles = dwork(34:45);         % углы ног в моменты наступления фаз (12 значений) первые шесть R, вторые 6 L
    phase_times = dwork(46:51);          % время начала фазы (6 значений)
    start_time = dwork(52);              % время начала помощи
    d_current_torque = dwork(53:54);     % производные моментов

    PHASES_TO_CONFIRM = 12;              % количество фаз, после которых ходьба считается распознанной (начало помощи)
    debounce_time = 0.4;                 % таймаут для изоляции дребезга
    angle_thresh_14 = 0;                 % ограничение угла для определения события для фаз 1 и 4
    angle_thresh_36 = 10;                % ограничение угла для определения события для фаз 3 и 6
    event_occurred = 0;                  % флаг - событие смены фаз
    angle_thresh_stop = [-20,55];        % диапазон допустимых углов положения ног
    time_stop = 0.3;                     % время, за которое система гасит ошибочную помощь
    imp_phases = zeros(1,6);             % вектор состояний фаз
    min_korr_derivative = 0.25;          % контроль максимальной задержки прихода фазы - STOP
    max_error_torque = 1.2;              % максимальная ошибка по моменту - контроль за вылетом помощи 

    % Выделение сигналов из входного вектора согласно протоколу:
    sample_trigger = u(4);               % если == 1, происходит обновление состояний
    alpha = u([1,5])*180/pi;                    % углы двух ног

    omega = u([2,6]);                    % угловые скорости двух ног
    eps = u([3,7]);                      % угловые ускорения двух ног - для контроля предельных ускорений
    torque_value = block.DialogPrm(1).Data;   % таблица заданных значений момента по фазам

    if sample_trigger == 1    % Триггер квантует работу алгоритма по частоте передачи CAN

% Конечный автомат - распознаем походку ++++++++++++++++++++++++++++++++++++
        % 1 - начало фазы переноса правой ноги
        % 2 - середина фазы переноса правой ноги
        % 3 - конец фазы переноса правой ноги
        % 4 - начало фазы переноса левой ноги
        % 5 - середина фазы переноса левой ноги
        % 6 - конец фазы переноса левой ноги
        % Фаза 1 начало
        if (omega_prev(1) < 0)&&(omega(1) > 0)&&(alpha(1) < angle_thresh_14)&&(t - phase_times(1) > debounce_time)
            % Переход угловой скорости через 0 снизу - c контролем дребезга
            % Логика контроля дребезга - задержка времени между поиском перехода
            % И отсутствие этого поиска выше угла threshold13
            if mod(phase_counter, 6) == 0  % Cобытие ожидается
                phase_counter = phase_counter + 1;
                if phase_times(1) ~= 0
                    step_period = t - phase_times(1);
                end
                phase_times(1) = t;
                phase_angles(1) = alpha(1);
                phase_angles(7) = alpha(2);
                event_occurred = 1;
                T_phaseR(1) = current_torque(1);
                T_phaseL(1) = current_torque(2);
            else                                % Фаза не в масть - STOP
                phase_counter = 0;
                stop_flag = 3;
                if last_reset_time == 0
                    last_reset_time = t;
                end
            end
        end
        % Фаза 2 начало

        if sign(alpha(1) - alpha(2)) ~= sign(d_alpha)
            % Скрещивание ног
            % Контроля дребезга нет - поиск ведется строго в своей зоне
            if mod(phase_counter, 6) == 1               % Событие ожидается
                phase_counter = phase_counter + 1;
                if phase_times(2) ~= 0
                    step_period = t - phase_times(2);
                end
                phase_times(2) = t;
                phase_angles(2) = alpha(1);
                phase_angles(8) = alpha(2);
                event_occurred = 1;
                T_phaseR(2) = current_torque(1);
                T_phaseL(2) = current_torque(2);
            end
        end    
        % Фаза 3 начало
        if (omega_prev(1) > 0)&&(omega(1) < 0)&&(alpha(1) > angle_thresh_36)
            % Переход угловой скорости через 0 сверху
            % Логика контроля дребезга - поиск только после начала фазы 1
            if mod(phase_counter, 6) == 2               % Событие ожидается
                phase_counter = phase_counter + 1;
                if phase_times(3) ~= 0
                    step_period = t - phase_times(3);
                end
                phase_times(3) = t;
                phase_angles(3) = alpha(1);
                phase_angles(9) = alpha(2);
                event_occurred = 1;
                T_phaseR(3) = current_torque(1);
                T_phaseL(3) = current_torque(2);
            end
        end
        % Фаза 4 начало
        if (omega_prev(2) < 0)&&(omega(2) > 0)&&(alpha(2) < angle_thresh_14)&&(t - phase_times(4) > debounce_time)
            % Переход угловой скорости через 0 снизу - c контролем дребезга
            % Логика контроля дребезга - задержка времени между поиском перехода
            % И отсутствие этого поиска выше угла threshold13
            if mod(phase_counter, 6) == 3  % Начинаем с нуля, или событие ожидается
                phase_counter = phase_counter + 1;
                if phase_times(4) ~= 0
                    step_period = t - phase_times(4);
                end
                phase_times(4) = t;
                phase_angles(4) = alpha(1);
                phase_angles(10) = alpha(2);
                event_occurred = 1;
                T_phaseR(4) = current_torque(1);
                T_phaseL(4) = current_torque(2);
            else                                % Фаза не в масть - STOP
                phase_counter = 0;
                stop_flag = 3;
                if last_reset_time == 0
                    last_reset_time = t;
                end
            end
        end
        % Фаза 5 начало
        if sign(alpha(1) - alpha(2)) ~= sign(d_alpha)
            % Скрещивание ног
            % Контроля дребезга нет - поиск ведется строго в своей зоне
            if mod(phase_counter, 6) == 4               % Событие ожидается
                phase_counter = phase_counter + 1;
                if phase_times(5) ~= 0
                    step_period = t - phase_times(5);
                end
                phase_times(5) = t;
                phase_angles(5) = alpha(1);
                phase_angles(11) = alpha(2);
                event_occurred = 1;
                T_phaseR(5) = current_torque(1);
                T_phaseL(5) = current_torque(2);
            end
        end    
        % Фаза 6 начало
        if (omega_prev(2) > 0)&&(omega(2) < 0)&&(alpha(2) > angle_thresh_36)
            % Переход угловой скорости через 0 сверху
            % Логика контроля дребезга - поиск только после начала фазы 1
            if mod(phase_counter, 6) == 5               % Событие ожидается
                phase_counter = phase_counter + 1;
                if phase_times(6) ~= 0
                    step_period = t - phase_times(6);
                end
                phase_times(6) = t;
                phase_angles(6) = alpha(1);
                phase_angles(12) = alpha(2);
                event_occurred = 1;
                T_phaseR(6) = current_torque(1);
                T_phaseL(6) = current_torque(2);
            end
        end
% Конечный автомат окончен +++++++++++++++++++++++++++++++++++++++++++++++++
% настраиваем заранее индексы событий - для простоты
        np2 = mod(phase_counter - 3,6) + 1;
        np1 = mod(phase_counter - 2,6) + 1;
        n =   mod(phase_counter - 1,6) + 1;
        nf1 = mod(phase_counter,6) + 1;
        nf2 = mod(phase_counter + 1,6) + 1;
        nf3 = mod(phase_counter + 3,6) + 1;
        tt = t;
        if (step_period > 0)&&(stop_flag == 0)
            if (event_occurred == 1) %&&(overflow_flag == 0)  % Пришло событие - перенастраиваем флаги и переменные
                xpp = phase_times(np2);                 % время этап n-2
                xp = phase_times(np1);                  % время этап n-1
                x = prev_time;                          % время этап n
                xf = phase_times(nf1) + step_period;    % время этап n+1
                xff = phase_times(nf2) + step_period;   % время этап n+2
                xfff = phase_times(nf3) + step_period;  % время этап n+3
            % Расчет коэффициентов цикла для ноги R
                ypp = T_phaseR(np2);                    % момент этап n-2
                yp = T_phaseR(np1);                     % момент этап n-1
                y = current_torque(1);                  % момент этап n
                yf = torque_value(nf1);                 % момент этап n+1
                yff = torque_value(nf2);                % момент этап n+2
                yfff = torque_value(nf3);               % момент этап n+3
                % Вычисляем производные во всех пяти узлах
                t_all = compute_akima_slopes([xpp, xp, x, xf, xff, xfff], [ypp, yp, y, yf, yff, yfff]);
                % Производные на конце третьего интервала (индекс  4)
                m_right = t_all(4);   % производная в точке xf
                % Получаем коэффициенты полинома для интервала [x, xf]
                hermite_coeffsR = hermite_coefficients_general(y, yf, d_current_torque(1), m_right, x, xf);
            % Расчет коэффициентов цикла для ноги L
                ypp = T_phaseL(np2);                    % момент этап n-2
                yp = T_phaseL(np1);                     % момент этап n-1
                y = current_torque(2);                  % момент этап n
                yf = torque_value(np2);                 % момент этап n+1
                yff = torque_value(np1);                % момент этап n+2
                yfff = torque_value(n);                 % момент этап n+3
                % Вычисляем производные во всех пяти узлах
                t_all = compute_akima_slopes([xpp, xp, x, xf, xff, xfff], [ypp, yp, y, yf, yff, yfff]);
                % Производные на конце третьего интервала (индекс  4)
                m_right = t_all(4);                     % производная в точке xf
                % Получаем коэффициенты полинома для интервала [x, xf]
                hermite_coeffsL = hermite_coefficients_general(y, yf, d_current_torque(2), m_right, x, xf);
                overflow_flag = 0;
            end
    % выход за пределы прогнозного времени - искусственная фаза и пересчет коэффициентов
            if  (t > phase_times(nf1) + step_period)&&(overflow_flag == 0)
                overflow_flag = 1;
                virtual_start_time = t;
                step_period = virtual_start_time - phase_times(nf1);
                % Расчет коэффициентов искусственного цикла для ноги R
                xpp = phase_times(np1);                 % время этап n-2
                xp = phase_times(n);                    % время этап n-1
                x = prev_time;                          % время этап n
                xf = phase_times(nf2) + step_period;    % время этап n+1
                xff = phase_times(nf3) + step_period;   % время этап n+2
                xfff = phase_times(np2) + step_period;  % время этап n+3
            % Расчет коэффициентов цикла для ноги R
                ypp = T_phaseR(np1);                    % момент этап n-2
                yp = T_phaseR(n);                       % момент этап n-1
                y = current_torque(1);                  % момент этап n
                yf = torque_value(nf2);                 % момент этап n+1
                yff = torque_value(nf3);                % момент этап n+2
                yfff = torque_value(np2);               % момент этап n+3
                % Вычисляем производные во всех пяти узлах
                t_all = compute_akima_slopes([xpp, xp, x, xf, xff, xfff], [ypp, yp, y, yf, yff, yfff]);
                % Производные на конце третьего интервала (индекс  4)
                m_right = t_all(4);   % производная в точке xf
                % Получаем коэффициенты полинома для интервала [x, xf]
                hermite_coeffsR = hermite_coefficients_general(y, yf, d_current_torque(1), m_right, x, xf);
            % Расчет коэффициентов цикла для ноги L
                ypp = T_phaseL(np1);                    % момент этап n-2
                yp = T_phaseL(n);                       % момент этап n-1
                y = current_torque(2);                  % момент этап n
                yf = torque_value(np1);                 % момент этап n+1
                yff = torque_value(n);                  % момент этап n+2
                yfff = torque_value(nf1);               % момент этап n+3
                % Вычисляем производные во всех пяти узлах
                t_all = compute_akima_slopes([xpp, xp, x, xf, xff, xfff], [ypp, yp, y, yf, yff, yfff]);
                % Производные на конце третьего интервала (индекс  4)
                m_right = t_all(4);                     % производная в точке xf
                % Получаем коэффициенты полинома для интервала [x, xf]
                hermite_coeffsL = hermite_coefficients_general(y, yf, d_current_torque(2), m_right, x, xf);
            end
        % замедляем время
            korr_derivative = 1;
            if (overflow_flag == 1)
                delta_time = phase_times(nf2) - phase_times(nf1);
                tt = virtual_start_time + delta_time*(t - virtual_start_time)/(t + delta_time - virtual_start_time);
                korr_derivative = delta_time^2/(t + delta_time - virtual_start_time)^2; % производная функции замедленного времени
                % Контроль поправки к ускорению. Если она велика - авария,
                % походка нестабильна
                if korr_derivative < min_korr_derivative
                    stop_flag = 1;
                    if last_reset_time == 0
                        last_reset_time = t;
                    end
                    overflow_flag = 0;
                end
            end
        % расчет моментов и их производных по кубическому сплайну Эрмидта
            current_torque(1) = hermite_coeffsR(1)*tt^3 + hermite_coeffsR(2)*tt^2 + hermite_coeffsR(3)*tt + hermite_coeffsR(4);
            current_torque(2) = hermite_coeffsL(1)*tt^3 + hermite_coeffsL(2)*tt^2 + hermite_coeffsL(3)*tt + hermite_coeffsL(4);
            d_current_torque(1) = (3*hermite_coeffsR(1)*tt^2 + 2*hermite_coeffsR(2)*tt + hermite_coeffsR(3))*korr_derivative;
            d_current_torque(2) = (3*hermite_coeffsL(1)*tt^2 + 2*hermite_coeffsL(2)*tt + hermite_coeffsL(3))*korr_derivative;
            % контроль превышения момента относительно заданного - STOP
            % сплайны могут быть нестабильны при резких изменениях движения
            maxT = max(torque_value)*max_error_torque;
            minT = min(torque_value)*max_error_torque;
            if (maxT < current_torque(1))||(maxT < current_torque(2))||...
               (minT > current_torque(1))||(minT > current_torque(2))
                stop_flag = 4;
                if last_reset_time == 0
                    last_reset_time = t;
                end
                overflow_flag = 0;
            end
        end
        % Контроль угловых отклонений ног, если не в диапазоне - STOP
        if (alpha(1) < angle_thresh_stop(1))||(alpha(1) > angle_thresh_stop(2))...
         ||(alpha(2) < angle_thresh_stop(1))||(alpha(2) > angle_thresh_stop(2))
            stop_flag = 2;
            if last_reset_time == 0
                last_reset_time = t;
            end
        end
        % Фактическое начало помощи (после гарантированного распознования)
        if (phase_counter > PHASES_TO_CONFIRM)&&(stop_flag == 0)
            if start_time == 0
               start_time = t;
            end
            % Вычисление коэффициента достоверности ходьбы (от 0 до 1) по сигмоидальной функции
            assist_gain = (t - start_time)^4 / ((t - start_time)^4 + 10);
        end
        if stop_flag > 0
            if t == last_reset_time
                % Настраиваем сплайн эрмидта на отработку останова
                hermite_coeffsR = hermite_coefficients_general(current_torque(1), 0, d_current_torque(1), 0, t, t + time_stop);
                hermite_coeffsL = hermite_coefficients_general(current_torque(2), 0, d_current_torque(2), 0, t, t + time_stop);
            end
            current_torque(1) = hermite_coeffsR(1)*t^3 + hermite_coeffsR(2)*t^2 + hermite_coeffsR(3)*t + hermite_coeffsR(4);
            current_torque(2) = hermite_coeffsL(1)*t^3 + hermite_coeffsL(2)*t^2 + hermite_coeffsL(3)*t + hermite_coeffsL(4);
            if t > last_reset_time + time_stop    % Останов помощи окончен - сбрасываем STOP
                current_torque = [0,0];
                phase_times = zeros(1,6);
                stop_flag = 0;
                step_period = 0;
                start_time = 0;
                assist_gain = 0;
                phase_counter = 0;
                last_reset_time = 0;
                T_phaseR = zeros(1,6);
                T_phaseL = zeros(1,6);
                virtual_start_time = 0;
                overflow_flag = 0;
                phase_angles = zeros(1,12);
            end
        end
        
    % формируем массив флагов событий
        if overflow_flag == 0
            imp_phases(n) = event_occurred;
        else
            %imp_phases(nf1) = 1;
        end
        prev_time = t;
        omega_prev = omega;
        d_alpha = alpha(1) - alpha(2);
    end  
    % Формирование выходных сигналов
    block.OutputPort(1).Data = [current_torque(1)*assist_gain; current_torque(2)*assist_gain; stop_flag];
    block.OutputPort(2).Data = imp_phases;
    block.OutputPort(3).Data = phase_counter;

    % Сохраняем обновлённые значения обратно в Dwork
    dwork(1) = phase_counter;
    dwork(2) = assist_gain;
    dwork(3) = last_reset_time;
    dwork(4) = stop_flag;
    dwork(5) = step_period;
    dwork(6) = d_alpha;
    dwork(7) = virtual_start_time;
    dwork(8) = overflow_flag;
    dwork(9) = prev_time;
    dwork(10:11) = omega_prev;
    dwork(12:13) = current_torque;
    dwork(14:17) = hermite_coeffsR;
    dwork(18:21) = hermite_coeffsL;
    dwork(22:27) = T_phaseR;
    dwork(28:33) = T_phaseL;
    dwork(34:45) = phase_angles;
    dwork(46:51) = phase_times;
    dwork(52) = start_time;
    dwork(53:54) = d_current_torque;
    block.Dwork(1).Data = dwork;
end

function Update(~)
end

function Terminate(~)
end