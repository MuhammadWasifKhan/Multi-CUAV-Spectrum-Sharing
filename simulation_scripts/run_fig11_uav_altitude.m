function Results=run_fig11_uav_altitude(varargin)
% Figure 11: C-UAV altitude vs. average secondary sum rate (Mbps).
% H = 60:20:200 m, one FIXED, COMMON altitude for all UAVs per run.
% The seven-block IAPR solver in functions/iapr_core.m is unchanged.
%
% Smoke: run_fig11_uav_altitude('smoke')
% Full:  run_fig11_uav_altitude
% Override: run_fig11_uav_altitude(struct('MC',20,'NDrops',10))
root=fileparts(fileparts(mfilename('fullpath')));
addpath(root);addpath(fullfile(root,'functions'));
Results=iapr_run_experiment('11',varargin{:});
end
