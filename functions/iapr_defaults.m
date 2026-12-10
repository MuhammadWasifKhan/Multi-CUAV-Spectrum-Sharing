function cfg=iapr_defaults()
% FINAL IAPR: seven-block AO settings, common across ALL paper figures.
% Keep user-confirmed values; alter study variable only inside the driver.
cfg=struct();
cfg.version='IAPR_FINAL7B_V3_EXPLICIT_DONOR_TRANSFER';
cfg.area=1000;cfg.H=100;cfg.U=3;cfg.K=6;cfg.J=6;cfg.M=6;cfg.Nt=8;
cfg.Bsc_lic=180e3;cfg.Bsc_un=180e3;cfg.N0_dBmHz=-169;
cfg.Pmax_lic=0.50;cfg.Pmax_un=0.50;
cfg.P_PBS=2.5;cfg.P_WIFI=1;
cfg.c=3e8;cfg.f_lic=2e9;cfg.f_un=5e9;
cfg.n_pbs=3.7;cfg.n_wifi=3;
cfg.sigmaSh_pbs_dB=8;cfg.sigmaSh_wifi_dB=6;
cfg.A2G=struct('a',9.61,'b',0.16,'etaLoS_dB',1,...
    'etaNLoS_dB',20,'sigmaLoS_dB',4,'sigmaNLoS_dB',6);
cfg.useRayleigh=true;cfg.useShadow=true;cfg.useShadowA2G=true;
cfg.GammaLic_dBm=-80;cfg.GammaUn_dBm=-80;
cfg.MM_iter=10;cfg.MM_leakFrac=1;cfg.MM_reg_alpha=1e-3;
cfg.QoS_target=0;
cfg.IAPR_COMPENSATION_WEIGHT=1.0;
cfg.IAPR_POWER_SCA_ITERS=4;
cfg.dt_fixed=5;cfg.T_flight=300;cfg.Vmax_UAV=5;cfg.Dmin_UAV=100;
cfg.AO_AP_iter=3;cfg.AO_traj_iter=5;cfg.alpha_traj=0.30;
cfg.fd_eps=1;cfg.Nsamp_traj=5;
cfg.trajSeedBase=77777;cfg.dropSeedBase=9000;
cfg.w_b=[cfg.area/2 cfg.area/2];
cfg.w_wifi=[cfg.area/2 cfg.area/2+200];
cfg.MC=200;cfg.NDrops=10;
cfg.csi_psi=0;
cfg.resume=true;
cfg.smoke=false;
end
