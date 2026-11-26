function comparar_melhorias(outAntes, outDepois, pastaSaida)
%COMPARAR_MELHORIAS  Compares two full-throttle runs of pwtsimplificado_longitudinal,
%   before and after the IRFOC control improvements (tools/add_melhorias_irfoc.m).
%
%   mdl = 'pwtsimplificado_longitudinal';
%   a = Simulink.SimulationInput(mdl);                       % improvements off
%   a = a.setVariable('use_fw_margin',0,'Workspace',mdl);
%   a = a.setVariable('use_fluxo',0,'Workspace',mdl);
%   a = a.setVariable('use_iq_lim_v',0,'Workspace',mdl);
%   comparar_melhorias(sim(a), sim(mdl))                     % -> docs/img/fw_margin.png
if nargin < 3
    pastaSaida = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'docs', 'img');
end
Vmax  = 168*0.95/sqrt(3);
ds_rpm = [2820 3310 3800 4290 4780] * 2970/2820;   % datasheet peak curve scaled to 168 V
ds_T   = [94 80 68 55 46];
c = {[0.55 0.55 0.55], [0.72 0.46 0.01]};
nomes = {'before: field weakening regulates at the voltage ceiling', 'after: 5 % voltage margin, flux model, voltage-limited Iq'};

f = figure('Color','w','Position',[100 100 1250 470],'Visible','off');
tl = tiledlayout(f,1,2,'TileSpacing','compact','Padding','compact');
a1 = nexttile; hold(a1,'on'); grid(a1,'on'); box(a1,'off')
a2 = nexttile; hold(a2,'on'); grid(a2,'on'); box(a2,'off')
outs = {outAntes, outDepois};
for i = 1:2
    o = outs{i}; g = @(n) squeeze(o.get(n).Data);
    t = o.get('wm').Time; k = 1:20:numel(t); t = t(k);
    rpm = g('wm'); rpm = rpm(k)*60/(2*pi);
    Te = g('Te'); Te = Te(k); Tr = g('Torque_ref'); Tr = Tr(k);
    Vd = g('Vd'); Vq = g('Vq'); V = hypot(Vd(k), Vq(k));
    sel = Tr > 90 & t > 0.3 & t < 9.4;
    plot(a1, rpm(sel), Te(sel), 'Color', c{i}, 'LineWidth', 1.8)
    plot(a2, t(t<9.4), V(t<9.4), 'Color', c{i}, 'LineWidth', 1.4)
end
plot(a1, ds_rpm, ds_T, 's-', 'Color', [0.11 0.42 0.52], 'MarkerFaceColor', [0.11 0.42 0.52])
xlabel(a1,'Motor speed (rpm)'); ylabel(a1,'Torque (N·m)'); xlim(a1,[2000 4600]); ylim(a1,[40 100])
legend(a1, [nomes, {'datasheet peak curve scaled to 168 V'}], 'Location','southwest','Box','off')
title(a1,'Torque–speed in field weakening')
yline(a2, Vmax, '--', 'voltage ceiling', 'Color', [0.70 0.15 0.15], 'LabelHorizontalAlignment','left')
yline(a2, 0.95*Vmax, ':', 'field-weakening reference with margin', 'Color', [0.11 0.42 0.52], 'LabelHorizontalAlignment','left')
xlabel(a2,'Time (s)'); ylabel(a2,'Applied phase voltage |V| (V, peak)'); ylim(a2,[40 100])
title(a2,'Voltage applied by the current controllers')
exportgraphics(f, fullfile(pastaSaida, 'fw_margin.png'), 'Resolution', 150); close(f)
fprintf('Figure saved in %s\n', fullfile(pastaSaida, 'fw_margin.png'));
end
