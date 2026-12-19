"""Cut the YOLO11-seg ONNX into the 5 outputs MaixPy's YOLO11 (mode 1, seg) expects on MaixCAM2."""
import sys, onnx, onnx.helper as h, onnx.utils
src, dst = sys.argv[1], sys.argv[2]
m = onnx.load(src)
outs = []
for i in range(3):
    name = f"det{i}"
    m.graph.node.append(h.make_node("Concat", [f"/model.23/cv2.{i}/cv2.{i}.2/Conv_output_0",
                                              f"/model.23/cv3.{i}/cv3.{i}.2/Conv_output_0"], [name], axis=1, name=name))
    outs.append(name)
outs += ["/model.23/Concat_2_output_0", "output1"]   # mask coefficients 1x32xN, prototypes 1x32xH/4xW/4
shapes = {"det0": [1, 73, 60, 80], "det1": [1, 73, 30, 40], "det2": [1, 73, 15, 20],
          "/model.23/Concat_2_output_0": [1, 32, 6300], "output1": [1, 32, 120, 160]}
del m.graph.output[:]
m.graph.output.extend([h.make_tensor_value_info(o, onnx.TensorProto.FLOAT, shapes[o]) for o in outs])
onnx.save(m, "tmp_full.onnx")
onnx.utils.extract_model("tmp_full.onnx", dst, ["images"], outs)
print(outs)
