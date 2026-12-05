%% Extract Front & Rear Cornering Stiffness from .tir (Zero Camber)
clear; clc;

% The .tir file is model from MagicFormulaTyreTool in matlab and the .tir is model
% from data taken from https://www.fsaettc.org/viewtopic.php?t=250&sid=7a0e6da9d00d498e2429bb3d219f1ae9

% 1. Load your .tir file(s)
tir = read_tir('C:\Users\haavi\OneDrive\Documents\TireData\test.tir');

% This parameters is taken from the excel file
m = 230;                    % Total vehicle mass with driver [kg]
g = 9.81;                   % Gravity [m/s^2]
L = 1650/1000;              % Wheelbase [m]
weight_dist_f = 0.449;      % Front weight distribution (44.9%)

b = L * weight_dist_f;      % Distance from CG to rear axle [m]
a = L - b;                  % Distance from CG to front axle [m]

% Static single-tire normal loads [N]
Fz_tire_f = (m * g * b) / (2 * L);
Fz_tire_r = (m * g * a) / (2 * L);

% 3. Compute single-tire cornering stiffness [N/rad] and [N/deg]
[Ca_f_rad, Ca_f_deg] = calc_Ca_zero_camber(tir, Fz_tire_f);
[Ca_r_rad, Ca_r_deg] = calc_Ca_zero_camber(tir,  Fz_tire_r);

% 4. Total axle cornering stiffness (2 tires per axle)
Ca_front_axle_deg = 2 * Ca_f_deg;
Ca_rear_axle_deg  = 2 * Ca_r_deg;

fprintf('Front Tire Ca: %.1f N/deg (%.0f N/rad) | Front Axle: %.1f N/deg\n', ...
    Ca_f_deg, Ca_f_rad, Ca_front_axle_deg);
fprintf('Rear  Tire Ca: %.1f N/deg (%.0f N/rad) | Rear  Axle: %.1f N/deg\n', ...
    Ca_r_deg, Ca_r_rad, Ca_rear_axle_deg);

%% --- Helper Functions ---
function [Ca_rad, Ca_deg] = calc_Ca_zero_camber(tir, Fz)
% Parameter description can be found on page 186 under headline pure slip
% from the book Tyre and Vehicle Dynamics Second Hans B. Pacejka
Fz0  = get_param(tir, 'FNOMIN', 1000);
LFZ0 = get_param(tir, 'LFZ0', 1);
LKY  = get_param(tir, 'LKY',  1);
Fz0_prime = Fz0 * LFZ0;

PKY1 = get_param(tir, 'PKY1', 0);
PKY2 = get_param(tir, 'PKY2', 1);
PKY4 = get_param(tir, 'PKY4', 2); % Defaults to 2 in MF 5.2

% Simplified zero-camber cornering stiffness [N/rad] this equation can be
% found on page 187 eq.4.E25 with gamma=0, zeta=1 from the
% book Tyre and Vehicle Dynamics Second Hans B. Pacejka
Kya = PKY1 * Fz0_prime * sin(PKY4 * atan(Fz / (PKY2 * Fz0_prime))) * LKY;

Ca_rad = abs(Kya);            % [N/rad]
Ca_deg = Ca_rad * (pi / 180); % [N/deg]
end

% Helper functions to read .tir parameters
function val = get_param(s, name, default_val)
if isfield(s, name)
    val = s.(name);
else
    val = default_val;
end
end

function params = read_tir(filename)
params = struct();
fid = fopen(filename, 'r');
assert(fid ~= -1, 'Could not open file: %s', filename);
while ~feof(fid)
    line = strtrim(fgetl(fid));
    if isempty(line) || startsWith(line, {'$', '!', '['})
        continue;
    end
    line = regexprep(line, '[\$!].*$', '');
    parts = strsplit(line, '=');
    if numel(parts) == 2
        key = matlab.lang.makeValidName(strtrim(parts{1}));
        val = str2double(strtrim(parts{2}));
        if ~isnan(val)
            params.(key) = val;
        end
    end
end
fclose(fid);
end
