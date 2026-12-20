"""仅供被原车启动器作为独立实验目录调用。"""
import sys
from pathlib import Path

if __name__=="__main__":
    model=Path(__file__).resolve().parent
    sys.path.insert(0,str(model.parents[1]))
    from vehicle_node import main
    main(model.name,sys.argv[1:])
