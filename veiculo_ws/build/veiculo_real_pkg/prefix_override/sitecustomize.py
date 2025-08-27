import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/marcella-almeida-santos/fundamentos_veiculos_autonomos/veiculo_ws/install/veiculo_real_pkg'
