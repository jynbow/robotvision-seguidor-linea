function R = analizar_corridas_ff(carpeta)
% ANALIZAR_CORRIDAS_FF  Metricas de las pruebas "con / sin feedforward".
%
%   R = analizar_corridas_ff('C:\ruta\a\los\csv')
%
% Lee todos los CSV que exporta RobotVision con el boton
% "EXPORTAR CSV + AJUSTE" (robotvision_control_<LEY>_<sinFF|conFF>_<fecha>.csv),
% calcula las metricas de cada corrida, las agrupa por ley x FF y genera:
%   - resumen_corridas.csv   : una fila por corrida
%   - resumen_ley_ff.csv     : media y desviacion por ley x FF
%   - fig_rms_error.png, fig_esfuerzo.png, fig_e_t_<LEY>.png
%
% Funciona en MATLAB y en Octave (no usa readtable).
%
% Metricas (solo muestras con el carro andando: ref_m1 o ref_m2 > 0):
%   rms_e      RMS del error normalizado de la camara (error_norm), linea vista
%   max_e      maximo |error_norm|
%   iae        integral de |error_norm| dt (s)
%   rms_e_cm   RMS de vec_error_eje_cm (distancia eje -> recta de v3), si hay vectores
%   rms_u      RMS de delta_rpm (esfuerzo de control, diferencia entre ruedas)
%   rms_du     RMS de d(delta)/dt (suavidad; volantazos = valores grandes)
%   ff_frac    RMS(ff_rpm) / RMS(delta_rpm): cuanto del giro lo pone el FF
%   pct_linea  % del tiempo con la linea detectada
%   perdidas   numero de veces que la linea se perdio (1 -> 0)
%   v_media    velocidad media del carro (m/s) con las RPM medidas
%   duracion   tiempo andando (s)

if nargin < 1, carpeta = pwd; end
R_RUEDA = 0.012;                       % radio de rueda [m] (N20 del espcar)
LEYES = {'PID','TS','MAMDANI','LQR','LQRPOSE'};
FFS   = {'sinFF','conFF'};

f = dir(fullfile(carpeta, 'robotvision_control_*.csv'));
if isempty(f), error('No hay CSV robotvision_control_*.csv en %s', carpeta); end

filas = {};
for i = 1:numel(f)
    nombre = f(i).name;
    tok = regexp(nombre, 'robotvision_control_([A-Z]+)_(sinFF|conFF)_', 'tokens', 'once');
    if isempty(tok)
        fprintf('  (omitido, sin etiqueta de ley/FF) %s\n', nombre); continue;
    end
    [h, D] = leer_csv(fullfile(carpeta, nombre));
    c = @(n) D(:, find(strcmp(h, n), 1));          % columna por nombre

    % (MATLAB no permite indexar c('x')(mov) directamente: primero a variable)
    tms = c('t_ms');  t = (tms - tms(1)) / 1000;
    mov = c('ref_m1_rpm') > 0 | c('ref_m2_rpm') > 0;
    if nnz(mov) < 10
        fprintf('  (omitido, el carro no anduvo) %s\n', nombre); continue;
    end
    det = c('linea_detectada');  e   = c('error_norm');   u  = c('delta_rpm');
    ff  = c('ff_rpm');           vv  = c('vec_valido');   ecm = c('vec_error_eje_cm');
    rpm = 0.5 * (c('rpm_m1_medida') + c('rpm_m2_medida'));
    t = t(mov); det = det(mov) > 0.5; e = e(mov); u = u(mov); ff = ff(mov);
    vv = vv(mov) > 0.5; ecm = ecm(mov); rpm = rpm(mov);

    dt  = [diff(t); 0];  dt(dt <= 0 | dt > 0.5) = 0;        % huecos de registro
    du  = [0; diff(u)] ./ max([1; diff(t)], 1e-3);
    m.ley = tok{1}; m.ff = tok{2}; m.archivo = nombre;
    m.rms_e    = sqrt(mean(e(det).^2));
    m.max_e    = max(abs(e(det)));
    m.iae      = sum(abs(e(det)) .* dt(det));
    m.rms_e_cm = NaN; if any(vv & det), m.rms_e_cm = sqrt(mean(ecm(vv & det).^2)); end
    m.rms_u    = sqrt(mean(u.^2));
    m.rms_du   = sqrt(mean(du(2:end).^2));
    m.ff_frac  = sqrt(mean(ff.^2)) / max(m.rms_u, 1e-6);
    m.pct_linea = 100 * mean(det);
    m.perdidas = sum(diff(double(det)) < 0);
    m.v_media  = mean(rpm) * 2 * pi / 60 * R_RUEDA;
    m.duracion = t(end) - t(1);
    m.t = t; m.e = e; m.det = det;
    filas{end+1} = m; %#ok<AGROW>
    fprintf('  %-8s %-6s rms_e=%.3f  rms_u=%.1f  perdidas=%d  %s\n', ...
        m.ley, m.ff, m.rms_e, m.rms_u, m.perdidas, nombre);
end
if isempty(filas), error('Ningun CSV valido.'); end
R = [filas{:}];

campos = {'rms_e','max_e','iae','rms_e_cm','rms_u','rms_du','ff_frac', ...
          'pct_linea','perdidas','v_media','duracion'};

% ---------- una fila por corrida
fid = fopen(fullfile(carpeta, 'resumen_corridas.csv'), 'w');
fprintf(fid, 'ley,ff,%s,archivo\n', strjoin(campos, ','));
for k = 1:numel(R)
    fprintf(fid, '%s,%s', R(k).ley, R(k).ff);
    for q = 1:numel(campos), fprintf(fid, ',%.5g', R(k).(campos{q})); end
    fprintf(fid, ',%s\n', R(k).archivo);
end
fclose(fid);

% ---------- media +- desviacion por ley x FF
fid = fopen(fullfile(carpeta, 'resumen_ley_ff.csv'), 'w');
fprintf(fid, 'ley,ff,n');
for q = 1:numel(campos), fprintf(fid, ',%s_media,%s_desv', campos{q}, campos{q}); end
fprintf(fid, '\n');
MED = nan(numel(LEYES), 2, numel(campos)); DES = MED;
for a = 1:numel(LEYES)
    for b = 1:2
        sel = strcmp({R.ley}, LEYES{a}) & strcmp({R.ff}, FFS{b});
        if ~any(sel), continue; end
        fprintf(fid, '%s,%s,%d', LEYES{a}, FFS{b}, nnz(sel));
        for q = 1:numel(campos)
            v = [R(sel).(campos{q})]; v = v(~isnan(v));
            if isempty(v), v = NaN; end
            MED(a,b,q) = mean(v); DES(a,b,q) = std(v);
            fprintf(fid, ',%.5g,%.5g', MED(a,b,q), DES(a,b,q));
        end
        fprintf(fid, '\n');
    end
end
fclose(fid);

% ---------- figuras: barras agrupadas sin FF / con FF
barras(MED(:,:,1), DES(:,:,1), LEYES, 'RMS error lateral (norm.)', ...
       fullfile(carpeta, 'fig_rms_error.png'));
barras(MED(:,:,5), DES(:,:,5), LEYES, 'RMS \Delta RPM (esfuerzo)', ...
       fullfile(carpeta, 'fig_esfuerzo.png'));

% ---------- e(t): primera corrida sin FF vs con FF, por ley
for a = 1:numel(LEYES)
    i0 = find(strcmp({R.ley}, LEYES{a}) & strcmp({R.ff}, 'sinFF'), 1);
    i1 = find(strcmp({R.ley}, LEYES{a}) & strcmp({R.ff}, 'conFF'), 1);
    if isempty(i0) && isempty(i1), continue; end
    fig = figure('Visible', 'off'); hold on; grid on; leg = {};
    if ~isempty(i0), plot(R(i0).t, R(i0).e, 'LineWidth', 1); leg{end+1} = 'sin FF'; end
    if ~isempty(i1), plot(R(i1).t, R(i1).e, 'LineWidth', 1); leg{end+1} = 'con FF'; end
    xlabel('t [s]'); ylabel('error lateral (norm.)'); title(LEYES{a}); legend(leg);
    print(fig, fullfile(carpeta, ['fig_e_t_' LEYES{a} '.png']), '-dpng', '-r150');
    close(fig);
end
fprintf('Listo: resumen_corridas.csv, resumen_ley_ff.csv y figuras en %s\n', carpeta);
end

% =====================================================================
function barras(M, S, leyes, etiqueta, archivo)
    fig = figure('Visible', 'off');
    hb = bar(M); hold on; grid on;
    ng = size(M,1); nb = size(M,2); ancho = min(0.8, nb/(nb+1.5));
    for b = 1:nb                                % barras de error (desviacion)
        x = (1:ng) - ancho/2 + (2*b-1) * ancho / (2*nb);
        errorbar(x, M(:,b), S(:,b), 'k.', 'LineStyle', 'none');
    end
    set(gca, 'XTick', 1:ng, 'XTickLabel', leyes);
    ylabel(etiqueta); legend(hb, {'sin FF','con FF'}, 'Location', 'northwest');
    print(fig, archivo, '-dpng', '-r150'); close(fig);
end

function [h, D] = leer_csv(archivo)
% Lector portable: salta lineas '#', convierte true/false a 1/0.
    fid = fopen(archivo, 'r'); h = {}; filas = {};
    while true
        l = fgetl(fid); if ~ischar(l), break; end
        l = strtrim(l); if isempty(l) || l(1) == '#', continue; end
        if isempty(h), h = strsplit(l, ','); continue; end
        l = regexprep(l, '\<true\>', '1'); l = regexprep(l, '\<false\>', '0');
        filas{end+1} = l; %#ok<AGROW>
    end
    fclose(fid);
    D = nan(numel(filas), numel(h));
    for k = 1:numel(filas)
        p = strsplit(filas{k}, ',');
        v = str2double(p); n = min(numel(v), numel(h));
        D(k, 1:n) = v(1:n);
    end
end
