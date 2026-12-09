function s = av2_nombreControl(p)
% Nombre del controlador lateral elegido con p.elegir_modelo (selector controlLateral).
    s = '';
    if ~isfield(p, 'elegir_modelo'), return; end
    nombres = {'Pure Pursuit', 'Stanley', 'LQR', 'MPC'};
    if p.elegir_modelo >= 1 && p.elegir_modelo <= 4, s = nombres{p.elegir_modelo}; end
end
