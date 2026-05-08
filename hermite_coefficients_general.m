function coeffs = hermite_coefficients_general(p0, p1, m0, m1, t0, t1)
% HERMITE_COEFFICIENTS_GENERAL Коэффициенты кубического полинома Эрмита на [t0, t1].
%   coeffs = hermite_coefficients_general(p0, p1, m0, m1, t0, t1) вычисляет
%   коэффициенты A3, A2, A1, A0 полинома P(t) = A3*t^3 + A2*t^2 + A1*t + A0,
%   удовлетворяющего условиям:
%       P(t0) = p0, P(t1) = p1, P'(t0) = m0, P'(t1) = m1.
%
%   Все входные аргументы — скаляры.
%   Выходной аргумент — вектор-столбец [A3; A2; A1; A0] (4×1).

    % Длина интервала
    h = t1 - t0;
    if h == 0
        error('Интервал интегрирования должен быть ненулевым (t0 ~= t1).');
    end

    % Коэффициенты для нормированного параметра u = (t - t0)/h
    a = 2*p0 - 2*p1 + h*(m0 + m1);   % при u^3
    b = -3*p0 + 3*p1 - h*(2*m0 + m1);% при u^2
    c = h * m0;                       % при u
    d = p0;                            % свободный член

    % Преобразование к коэффициентам при степенях t
    invh  = 1 / h;
    invh2 = invh^2;
    invh3 = invh^3;

    A3 = a * invh3;
    A2 = -3*t0 * a * invh3 + b * invh2;
    A1 = 3*t0^2 * a * invh3 - 2*t0 * b * invh2 + c * invh;
    A0 = -t0^3 * a * invh3 + t0^2 * b * invh2 - t0 * c * invh + d;

    % Сборка выходного вектора
    coeffs = [A3; A2; A1; A0];
end