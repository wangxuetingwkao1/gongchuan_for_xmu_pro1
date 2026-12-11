"""数值输入不加业务上下限；参数含义和数据类型由对应功能解释。"""
import sys

def unlimit_numeric_input(editor):
    editor.setRange(-sys.float_info.max, sys.float_info.max)
