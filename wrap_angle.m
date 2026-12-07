function a = wrap_angle(a)
% Ramene l'angle dans (-pi, pi].
a = mod(a + pi, 2*pi);
a(a <= 0) = a(a <= 0) + 2*pi;
a = a - pi;
end
