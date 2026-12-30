/* 由 Pages 发布脚本在公共界面之前载入。只允许下载固定路径的生成文件。 */
"use strict";
window.dm02Pages = (() => {
  const data=JSON.parse(document.getElementById("pages-data").textContent);
  const engine=createPages(data);
  let base;
  async function api(route,body) {
    if (route==="manifest") return data;
    if (route==="validate") return engine.validate(body);
    throw new Error("此功能需要本地配置器");
  }

  function download(filename,bytes,type) {
    const url=URL.createObjectURL(new Blob([bytes],{type}));
    const a=document.createElement("a");
    a.href=url;
    a.download=filename;
    document.body.append(a);
    a.click();
    a.remove();
    setTimeout(()=>URL.revokeObjectURL(url),60000);
  }

  async function save(kind) {
    if (busy || pending || !report?.ok) return;
    freeze(true);
    try {
      const output=engine.render(cfg);
      if (kind==="json") {
        download("project_config.json",output["project_config.json"],"application/json");
        message("已导出配置，可用“导入配置”继续编辑。");
        return;
      }
      const full=kind==="full";
      const files=Object.create(null);
      if (full) {
        message("正在加载固件底座并打包…");
        if (!base) {
          const response=await fetch(data.archive);
          if (!response.ok) throw new Error("固件底座下载失败，请刷新后重试");
          const bytes=await response.arrayBuffer();
          const hash=Array.from(new Uint8Array(await crypto.subtle.digest("SHA-256",bytes)),
            n=>n.toString(16).padStart(2,"0")).join("");
          if (hash!==data.sha256) throw new Error("网站版本已更新，请保存配置后刷新重试");
          base=fflate.unzipSync(new Uint8Array(bytes));
        }
        Object.assign(files,base);
      }
      for (const [path,text] of Object.entries(output)) files[path]=fflate.strToU8(text);
      // 增量包从空文件集开始，路径相对现有工程根目录，不携带任务骨架。
      const zip=fflate.zipSync(full?{[cfg.project_name]:files}:files,{level:4});
      download(cfg.project_name+(full?"":"-update")+".zip",zip,"application/zip");
      message(full?"解压后用 CLion 打开含 CMakeLists.txt 的目录。":"将增量包解压至同版本工程根目录。包内仅含 4 个托管文件。");
    } catch (err) {message(err.message,true)}
    finally {freeze(false)}
  }

  function mount() {
    document.querySelector(".status").lastChild.textContent="配置仅在浏览器内处理";
    $("directory").closest("label").hidden=true;
    document.querySelector(".build-row").hidden=true;
    $("downloads").hidden=false;
    $("generate").querySelector("span").textContent="下载完整工程 ZIP";
    $("generate").onclick=()=>save("full");
    $("patch").onclick=()=>save("patch");
    $("saveJson").onclick=()=>save("json");
    $("open").lastChild.textContent="导入配置";
    const input=$("importJson");
    $("open").onclick=()=>input.click();
    input.onchange=async()=>{
      const file=input.files[0];
      if (!file) return;
      freeze(true);
      try {
        if (file.size>1024*1024) throw new Error("配置文件超过 1 MiB");
        const loaded=engine.validate(JSON.parse(await file.text()));
        if (!loaded.ok) throw new Error(loaded.errors.join("\n"));
        setProject(loaded.config,"","",loaded.migrated);
        message(loaded.migrated ? "旧配置已换算为输出轴 rad/s，请下载新版完整工程并迁移手写任务。" :
          "已加载 "+loaded.config.project_name+"。从旧框架升级到 Pure C 时，请下载完整工程。");
      } catch (err) {
        message("导入失败，当前配置已保留。\n"+err.message,true);
      } finally {
        input.value="";
        freeze(false);
      }
    };
  }
  return {api,mount,scope:"新建或从旧框架升级到 Pure C，请下载完整 ZIP 并单独迁移手写任务。\n\n同版底座更新时导入 project_config.json，将增量包解压至工程根目录。包内不含 4_Task。"};
})();
