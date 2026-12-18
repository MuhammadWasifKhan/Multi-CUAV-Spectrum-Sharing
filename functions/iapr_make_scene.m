function scene=iapr_make_scene(cfg,drop,maxK,maxJ,maxM)
% Paired spatial geometry: take prefixes for variable K/J/M within a drop.
% No changes to unchanged positions when the swept population increases.
rng(cfg.dropSeedBase+drop,'twister');
scene.WSall=cfg.area*rand(maxK,2);
scene.WPall=cfg.area*rand(maxJ,2);
scene.WWall=cfg.area*rand(maxM,2);
shadow=struct();
shadow.pbs_su_dB=cfg.sigmaSh_pbs_dB*randn(maxK,1);
shadow.wifi_su_dB=cfg.sigmaSh_wifi_dB*randn(maxK,1);
shadow.a2g_su_z=randn(maxK,1);
shadow.a2g_pu_z=randn(maxJ,1);
shadow.a2g_wu_z=randn(maxM,1);
scene.ShadowAll=shadow;
scene=iapr_scene_prefix(scene,cfg.K,cfg.J,cfg.M);
end
function s=iapr_scene_prefix(s,K,J,M)
s.WS=s.WSall(1:K,:);
s.WP=s.WPall(1:J,:);
s.WW=s.WWall(1:M,:);
s.Shadow=struct(...
  'pbs_su_dB',s.ShadowAll.pbs_su_dB(1:K),...
  'wifi_su_dB',s.ShadowAll.wifi_su_dB(1:K),...
  'a2g_su_z',s.ShadowAll.a2g_su_z(1:K),...
  'a2g_pu_z',s.ShadowAll.a2g_pu_z(1:J),...
  'a2g_wu_z',s.ShadowAll.a2g_wu_z(1:M));
end
