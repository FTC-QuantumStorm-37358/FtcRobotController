package org.firstinspires.ftc.teamcode.quantumstorm.Diagnostics;

import java.nio.file.*;
import java.nio.charset.StandardCharsets;
import java.io.File;
import java.util.stream.Stream;

/** Real disk writes: session retention, bounded rotation, error handling and sampling. */
public final class DiagnosticRecorderChecks {
    private static void check(boolean ok,String why){if(!ok)throw new AssertionError(why);}
    private static String read(Path p)throws Exception{return new String(Files.readAllBytes(p),StandardCharsets.UTF_8);}
    public static void main(String[] args)throws Exception{
        Path dir=Files.createTempDirectory("ftc-recorder-checks");
        try {
            DiagnosticRecorder log=new DiagnosticRecorder(dir.toFile(),"test",4096,3);
            check(log.due("INIT"),"First state is immediate");
            check(!log.due("INIT"),"Repeated state is rate limited");
            check(log.due("RUN"),"State change bypasses rate limit");
            log.record("ShooterDiag","targetRpm=2970 actualRpm=2957 volts=12.8");
            log.record("RobotDiag","event=ERROR details=line1\nline2");
            log.close();
            File[] files=dir.toFile().listFiles((d,n)->n.startsWith("qs-"));
            check(files!=null&&files.length==1,"One file for short session");
            String contents=read(files[0].toPath());
            check(contents.contains("event=INIT")&&contents.contains("event=END"),"INIT and END flushed on close");
            check(contents.contains("targetRpm=2970")&&contents.contains("details=line1 line2"),"Samples and multiline errors preserved");
            check(contents.contains("session=")&&contents.contains("elapsed=")&&contents.contains("dropped=0"),"Session and loss metadata");
            Files.write(dir.resolve("user-notes.txt"),new byte[]{42});
            for(int run=0;run<3;run++){
                try(DiagnosticRecorder rotated=new DiagnosticRecorder(dir.toFile(),"rotation",1024,3)){
                    for(int i=0;i<50;i++)rotated.record("ShooterDiag","sample="+i+" targetRpm=2970 volts=12.8");
                }
            }
            files=dir.toFile().listFiles((d,n)->n.startsWith("qs-"));
            check(files!=null&&files.length==3,"Rotation bounded across sessions");
            for(File file:files)check(file.length()<=1024,"Each rotated file stays within byte limit");
            check(Files.exists(dir.resolve("user-notes.txt")),"Only our own logs rotated");
            try(DiagnosticRecorder failed=new DiagnosticRecorder(dir.resolve("user-notes.txt").toFile(),"bad-path",1024,3)){
                failed.record("ShooterDiag","targetRpm=2970");
                failed.close();
                check(failed.status().startsWith("LOG ERROR:"),"Disk failure reported without throwing into control loop");
            }
            System.out.println("Persistent diagnostics: sampling, flush, rotation, session retention and disk-error checks passed.");
        }finally{
            try(Stream<Path> paths=Files.walk(dir)){paths.sorted(java.util.Comparator.reverseOrder()).forEach(p->{try{Files.delete(p);}catch(Exception e){throw new RuntimeException(e);}});}
        }
    }
}
