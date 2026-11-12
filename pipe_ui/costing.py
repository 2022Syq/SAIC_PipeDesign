"""Versioned component quantities and editable, explicitly estimated prices."""
from __future__ import annotations

import copy
from decimal import Decimal, ROUND_HALF_UP
import hashlib
import json
import math

import settings
from .geometry import RouteCurve


def default_prices():
    # Demonstration assumptions, not a supplier quote or a market price survey.
    rows = []
    prices = {"metal_9":18,"metal_12":25,"metal_16":35,"metal_19_05":45,
              "hose_8DE3":35,"hose_11DE3":45,"hose_15DE3":60}
    for spec,price in prices.items():
        kind = "aluminum" if spec.startswith("metal") else "hose"
        rows.append(dict(key=f"{kind}:{spec}",label=f"{settings.PIPE_SPECS[spec]['material']} / {spec}",
                         unit="米",price=price,estimated=True))
    for spec in ("hose_8DE3","hose_11DE3","hose_15DE3"):
        rows.append(dict(key=f"sleeve:{spec}",label=f"配套铝套 / {spec}",unit="件",price=3,estimated=True))
    for key,label,price in (("bend","弯管加工",2),("weld","焊接",5),("assembly","接头装配",8)):
        rows.append(dict(key=key,label=label,unit="处",price=price,estimated=True))
    return {"currency":"CNY", "tax_included":False,"loss_percent":0.,"rows":rows,"quantities":{}}


def number(value, label, nullable=False):
    if value is None and nullable:
        return None
    if isinstance(value,bool):
        raise ValueError(f"{label} 必须是非负有限数")
    result=float(value)
    if not math.isfinite(result) or result<0:
        raise ValueError(f"{label} 必须是非负有限数")
    return result


def validate_prices(payload):
    result=copy.deepcopy(payload)
    result.update(currency="CNY",tax_included=False)
    result["loss_percent"]=number(result.get("loss_percent",0),"损耗率")
    keys=set()
    for row in result.get("rows",[]):
        key=str(row["key"]).strip()
        if not key or key in keys:
            raise ValueError("计价项目代码不能为空或重复")
        keys.add(key); row["key"]=key
        if row["unit"] not in {"米","件","处"}:
            raise ValueError("计价单位必须为米、件或处")
        expected = "米" if key.startswith(("aluminum:", "hose:")) else "件" if key.startswith("sleeve:") else "处" if key in {"bend", "weld", "assembly"} else None
        if expected and row["unit"] != expected:
            raise ValueError(f"{key} 按 {expected} 计价；不同计价方式请添加独立项目")
        row["price"]=number(row.get("price"),"单价",True)
        row["estimated"]=bool(row.get("estimated",True))
        row["label"]=str(row.get("label",key))
    for pipe,values in result.setdefault("quantities",{}).items():
        for key,value in values.items():
            values[key]=number(value,"加工/附加项目数量",True)
    return result


def route_version(route):
    value={key:route.get(key) for key in ("pipe_id","segments","pipe_segments","component_segments","editor_waypoints","edit_settings")}
    return hashlib.sha256(json.dumps(value,sort_keys=True,ensure_ascii=False,allow_nan=False).encode()).hexdigest()[:16]


def money(quantity,price):
    if quantity is None or price is None:
        return None
    return float((Decimal(str(quantity))*Decimal(str(price))).quantize(Decimal(".01"),rounding=ROUND_HALF_UP))


def build_costs(routes,config,prices):
    from main3 import physical_bends
    prices=validate_prices(prices)
    lookup={r["key"]:r for r in prices["rows"]}
    pipes={p.pipe_id:p for p in config.pipes} if config else {}
    materials=[]; details=[]; summary=[]
    price_version=hashlib.sha256(json.dumps(prices,sort_keys=True,ensure_ascii=False).encode()).hexdigest()[:16]
    for route in routes:
        pipe_id=route["pipe_id"]; pipe=pipes[pipe_id]; version=route_version(route)
        v3=route.get("constraint_version")=="v3"
        overrides=pipe.engineering_parameters
        def charge(key,component,length=None,count=None):
            row=lookup.get(key,{"label":key,"unit":"米" if length is not None else "处","price":None,"estimated":True})
            quantity=length/1000*(1+prices["loss_percent"]/100) if row["unit"]=="米" and length is not None else count if row["unit"]!="米" else None
            details.append(dict(pipe_id=pipe_id,route_version=version,component=component,key=key,label=row["label"],unit=row["unit"],
                quantity=quantity,price=row["price"],amount=money(quantity,row["price"]),estimated=row["estimated"],
                status="待确认数量" if quantity is None else "待定价" if row["price"] is None else "估算" if row["estimated"] else "已确认单价"))
        metal_bends=0
        for index,component in enumerate(route.get("component_segments",[]),1):
            kind=component["kind"]; spec_id=component["spec_id"]
            spec=settings.PIPE_SPECS.get(spec_id,{})
            prefix="metal" if kind=="aluminum" else "hose"
            length=RouteCurve(component["segments"]).length
            cid=f"{pipe_id}-{index:02d}"
            sleeve=kind=="sleeve"
            outer_diameter=2*component["outer_radius"]
            inner_diameter=component.get("inner_diameter", overrides.get(prefix+"_inner_diameter",spec.get("inner_diameter")))
            wall_thickness=component.get("wall_thickness", overrides.get(prefix+"_wall_thickness",spec.get("wall_thickness")))
            materials.append(dict(pipe_id=pipe_id,route_version=version,component=cid,kind=kind,spec=spec_id,
                material=None if sleeve else overrides.get(prefix+"_material",spec.get("material")),
                outer_diameter=outer_diameter,
                inner_diameter=inner_diameter,
                wall_thickness=wall_thickness,
                length_mm=length,count=1,
                minimum_bend_radius=None if sleeve or (kind=="hose" and not v3) else 3*outer_diameter if kind=="hose" else overrides.get(prefix+"_bend_radius_minimum",spec.get("minimum_bend_radius")),
                radius_rule="旧规则，未做 v3 复核" if not v3 else "直铝套" if sleeve else "R > 3 × 实际外径（严格大于）" if kind=="hose" else "SAAA 金属下限"))
            charge(f"{kind}:{spec_id}",cid,length,1)
            if kind=="aluminum":
                metal_bends+=len(physical_bends(component["segments"]))
        charge("bend","金属完整制造弯",count=metal_bends)
        quantities=prices["quantities"].get(pipe_id,{})
        for key in ("weld","assembly"):
            charge(key,key,count=quantities.get(key))
        for key,row in lookup.items():
            if key not in {"bend","weld","assembly"} and not key.startswith(("aluminum:","hose:","sleeve:")):
                charge(key,row["label"],count=quantities.get(key),length=quantities.get(key)*1000 if row["unit"]=="米" and quantities.get(key) is not None else None)
        items=[r for r in details if r["pipe_id"]==pipe_id]
        subtotal=float(sum((Decimal(str(r["amount"])) for r in items if r["amount"] is not None),Decimal(0)))
        missing=sum(r["amount"] is None for r in items)
        summary.append(dict(pipe_id=pipe_id,route_version=version,subtotal=subtotal,total=None if missing else subtotal,
            unresolved=missing,estimated=any(r["estimated"] for r in items),formal_valid=bool(route.get("formal_valid"))))
    subtotal=float(sum((Decimal(str(r["subtotal"])) for r in summary),Decimal(0)))
    return dict(schema_version="3.0",price_version=price_version,price_snapshot=prices,materials=materials,details=details,summary=summary,
        subtotal=subtotal,total=None if any(r["unresolved"] for r in summary) else subtotal,
        notice="人民币，不含税；预填价格为演示估算，未经供应商报价确认。未通过校核的路线仅作草稿估算。")


def export_xlsx(report,path):
    from openpyxl import Workbook
    from openpyxl.styles import Font, PatternFill, Alignment
    wb=Workbook(); wb.remove(wb.active)
    sheets=[("材料参数表","materials",[("pipe_id","管路"),("route_version","路线版本"),("component","组件"),("kind","类型"),("material","材料/牌号"),("spec","规格"),("outer_diameter","外径 mm"),("inner_diameter","内径 mm"),("wall_thickness","壁厚 mm"),("length_mm","真实长度 mm"),("count","数量"),("minimum_bend_radius","弯曲半径边界 mm"),("radius_rule","半径判定规则")]),
            ("成本明细","details",[("pipe_id","管路"),("route_version","路线版本"),("component","组件/工序"),("label","项目"),("unit","单位"),("quantity","计费数量"),("price","单价 CNY"),("amount","金额 CNY"),("status","状态")]),
            ("汇总","summary",[("pipe_id","管路"),("route_version","路线版本"),("subtotal","已定价小计 CNY"),("total","完整合计 CNY"),("unresolved","未定项数"),("estimated","含估算价"),("formal_valid","路线正式有效")])]
    for title,key,columns in sheets:
        ws=wb.create_sheet(title)
        ws.append([report["notice"]]); ws.merge_cells(start_row=1,start_column=1,end_row=1,end_column=len(columns))
        ws.cell(1,1).alignment=Alignment(wrap_text=True); ws.row_dimensions[1].height=36
        ws.append([label for _,label in columns])
        for row in report[key]:
            ws.append(["未提供/待确认" if row.get(field) is None else row[field] for field,_ in columns])
        for row in ws.iter_rows(min_row=3):
            for cell in row:
                if isinstance(cell.value,str):
                    cell.data_type="s"  # User-entered labels must never become spreadsheet formulas.
                elif isinstance(cell.value,(int,float)):
                    cell.number_format="0.00"
        for cell in ws[2]:
            cell.font=Font(bold=True,color="FFFFFF");cell.fill=PatternFill("solid",fgColor="23546B")
        for column in ws.columns:
            ws.column_dimensions[column[1].column_letter].width=22
        ws.freeze_panes="C3"; ws.auto_filter.ref=f"A2:{ws.cell(max(2,ws.max_row),len(columns)).coordinate}"
    ws=wb["汇总"]
    ws.append(["整套已定价小计",report["subtotal"]]);ws.append(["整套完整合计",report["total"] if report["total"] is not None else "存在待定项"])
    ws.append(["报价版本",report["price_version"]]);ws.append(["损耗率 %",report["price_snapshot"]["loss_percent"]])
    wb.save(path)
