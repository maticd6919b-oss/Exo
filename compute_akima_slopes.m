function t = compute_akima_slopes(x, y)
% Вычисляет производные в узлах по методу Акимы.
%   x - вектор длины m
%   y - матрица N×m
%   t - матрица N×m, где t(:,i) - производная в узле i для всех координат.

    m = length(x);
    N = size(y, 1);

    % Разности аргументов
    h = diff(x);                % длина m-1

    % Наклоны отрезков d = (y(i+1)-y(i))/h(i)   (размер N×(m-1))
    d = diff(y, 1, 2) ./ h;     % поэлементное деление с расширением

    % Если точек мало, используем простую линейную интерполяцию
    if m == 2
        t = [d, d];
        return;
    end

    % Линейная экстраполяция разностей слева (три дополнительных столбца)
    d_left1 = 2*d(:,1) - d(:,2);        % d0
    d_left2 = 2*d_left1 - d(:,1);       % d_{-1}
    d_left3 = 2*d_left2 - d_left1;      % d_{-2}

    % Линейная экстраполяция разностей справа
    d_right1 = 2*d(:,end) - d(:,end-1); % d_{n+1}
    d_right2 = 2*d_right1 - d(:,end);   % d_{n+2}
    d_right3 = 2*d_right2 - d_right1;   % d_{n+3}

    % Расширенная матрица разностей: N×( (m-1)+6 ) = N×(m+5)
    d_ext = [d_left3, d_left2, d_left1, d, d_right1, d_right2, d_right3];

    % Инициализация производных
    t = zeros(N, m);

    % Для каждого узла i берём четыре разности из d_ext (индексы i+1 .. i+4)
    % и вычисляем взвешенное среднее
    for i = 1:m
        d1 = d_ext(:, i+1);
        d2 = d_ext(:, i+2);
        d3 = d_ext(:, i+3);
        d4 = d_ext(:, i+4);  % d4 не используется в весах, но нужен для полноты

        % Веса
        w1 = abs(d3 - d2);
        w2 = abs(d2 - d1);
        denom = w1 + w2;

        % Избегаем деления на ноль
        zero_denom = (denom == 0);
        t_i = zeros(N, 1);

        % Там, где знаменатель не ноль
        mask = ~zero_denom;
        if any(mask)
            t_i(mask) = (w1(mask).*d2(mask) + w2(mask).*d3(mask)) ./ denom(mask);
        end

        % Там, где знаменатель ноль, используем среднее d2 и d3
        if any(zero_denom)
            t_i(zero_denom) = (d2(zero_denom) + d3(zero_denom)) / 2;
        end

        t(:, i) = t_i;
    end
end